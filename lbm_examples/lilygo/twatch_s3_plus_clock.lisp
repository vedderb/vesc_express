; LilyGO T-Watch S3 Plus example clock.
;
; Needs the firmware built with -DHW_NAME="T-Watch S3 Plus", which provides
; pmu-read, pmu-write, pmu-bat-v, pmu-bat-pct and twatch-power-off.
;
; What is stored where:
;   - The time lives in the PCF8563 RTC, kept as UTC. The RTC keeps running
;     from the battery while the watch is powered off.
;   - The UTC offset is kept in EEPROM slot tz-slot (NVS flash).
;   - When the GPS has a fix, the RTC is set from GPS time automatically.
;
; Side button (through the PMU):
;   Clock view : short press = power off, long press (~1.5 s) = set mode.
;   Set mode   : short press = step the highlighted field,
;                long press  = save field and go to the next one.
;                Fields: UTC offset, year, month, day, hour, minute.
;                After minute the time is written to the RTC (seconds = 0).
;                60 s without a press leaves set mode without saving.
;   Holding the button for 4 s forces power off (PMU hardware).
; The watch also powers off by itself after on-time seconds in the clock
; view. A short press boots it again.
;
; From the REPL: (rtc-set-utc 2026 12 20 13 30 0) or (tz-set 60).
;
; NOTE: Untested on hardware. The PMU button bits (0x49 bits 2 and 3) are
; from memory of XPowersLib; check them against the AXP2101 datasheet.
; Summer/winter time is not handled: change the UTC offset instead.

(import "font_16_26.bin" 'font)

(def on-time 30.0)   ; Seconds in clock view before automatic power off
(def set-timeout 60.0)
(def tz-slot 0)      ; EEPROM slot for the UTC offset in minutes

; Shared I2C bus: PMU 0x34, RTC 0x51, IMU 0x19, haptics 0x5A.
; The pins must be given, otherwise port 0 moves away from the PMU.
(i2c-start 'rate-400k 10 11)

; ST7789 240x240: SD0=13 CLK=18 CS=12 RST=none DC=38, 40 MHz
(disp-load-st7789 13 18 12 -1 38 40)
(disp-reset)
(ext-disp-orientation 0)
(gpio-write 45 1) ; Backlight on

(def img (img-buffer 'indexed4 240 240))
(def colors '(0x000000 0xffffff 0x00b4ff 0xff4040))
(def c-text 1)
(def c-dim 2)
(def c-hi 3)

; ---------- Calendar helpers (minutes since 1970, fits in 28 bits) ----------

(defun days-from-civil (y m d) {
        (if (<= m 2) (setq y (- y 1)))
        (var era (/ y 400))
        (var yoe (- y (* era 400)))
        (var doy (+ (/ (+ (* 153 (if (> m 2) (- m 3) (+ m 9))) 2) 5) (- d 1)))
        (var doe (- (+ (* yoe 365) (/ yoe 4) doy) (/ yoe 100)))
        (- (+ (* era 146097) doe) 719468)
})

; Returns (year month day)
(defun civil-from-days (z) {
        (setq z (+ z 719468))
        (var era (/ z 146097))
        (var doe (- z (* era 146097)))
        (var yoe (/ (- (+ (- doe (/ doe 1460)) (/ doe 36524)) (/ doe 146096)) 365))
        (var doy (- doe (- (+ (* 365 yoe) (/ yoe 4)) (/ yoe 100))))
        (var mp (/ (+ (* 5 doy) 2) 153))
        (var d (+ (- doy (/ (+ (* 153 mp) 2) 5)) 1))
        (var m (if (< mp 10) (+ mp 3) (- mp 9)))
        (list (+ yoe (* era 400) (if (<= m 2) 1 0)) m d)
})

(defun days-in-month (y m)
    (- (days-from-civil (if (= m 12) (+ y 1) y) (if (= m 12) 1 (+ m 1)) 1)
        (days-from-civil y m 1)))

; (y mo d h mi s) <-> minutes since epoch plus seconds
(defun to-minutes (tm)
    (+ (* (days-from-civil (ix tm 0) (ix tm 1) (ix tm 2)) 1440) (* (ix tm 3) 60) (ix tm 4)))

(defun from-minutes (mins secs) {
        (var date (civil-from-days (/ mins 1440)))
        (var rm (mod mins 1440))
        (list (ix date 0) (ix date 1) (ix date 2) (/ rm 60) (mod rm 60) secs)
})

; ---------- UTC offset in EEPROM ----------

(def tz (eeprom-read-i tz-slot))
(setq tz (if tz (to-i tz) 0))

(defun tz-set (minutes) {
        (setq tz minutes)
        (eeprom-store-i tz-slot minutes)
})

(defun tz-str (minutes) {
        (var a (if (< minutes 0) (- 0 minutes) minutes))
        (str-join (list "UTC" (if (< minutes 0) "-" "+")
            (str-from-n (/ a 60) "%d") ":" (str-from-n (mod a 60) "%02d"))
}))

; ---------- RTC (PCF8563 at 0x51), holds UTC ----------

(def rtc-addr 0x51)
(def rtc-buf (bufcreate 7))

(defun from-bcd (b) (+ (* (shr b 4) 10) (bitwise-and b 0x0f)))
(defun to-bcd (v) (bitwise-or (shl (/ v 10) 4) (mod v 10)))

; Returns UTC (y mo d h mi s), or nil on a bus error or if the RTC lost
; power since it was last set.
(defun rtc-read-utc ()
    (if (and (= (i2c-tx-rx rtc-addr '(2) rtc-buf) 0)
            (= (bitwise-and (bufget-u8 rtc-buf 0) 0x80) 0))
        (list
            (+ 2000 (from-bcd (bufget-u8 rtc-buf 6)))
            (from-bcd (bitwise-and (bufget-u8 rtc-buf 5) 0x1f))
            (from-bcd (bitwise-and (bufget-u8 rtc-buf 3) 0x3f))
            (from-bcd (bitwise-and (bufget-u8 rtc-buf 2) 0x3f))
            (from-bcd (bitwise-and (bufget-u8 rtc-buf 1) 0x7f))
            (from-bcd (bitwise-and (bufget-u8 rtc-buf 0) 0x7f)))
        nil))

(defun rtc-set-utc (year month day hour min sec)
    (= (i2c-tx-rx rtc-addr
            (list 2 (to-bcd sec) (to-bcd min) (to-bcd hour) (to-bcd day)
                0 (to-bcd month) (to-bcd (- year 2000))))
        0))

(defun utc-to-local (tm)
    (if tm (from-minutes (+ (to-minutes tm) tz) (ix tm 5)) nil))

(defun local-to-utc (tm)
    (from-minutes (- (to-minutes tm) tz) (ix tm 5)))

; ---------- GPS time sync ----------

(def gps-synced nil)

(defun gps-sync () {
        ; gnss-date-time: (year month day hour min sec ms), year -1 if none
        (var g (gnss-date-time))
        (if (and (not gps-synced) (>= (ix g 0) 2025) (< (gnss-age) 2.0))
            (if (rtc-set-utc (ix g 0) (ix g 1) (ix g 2) (ix g 3) (ix g 4) (ix g 5))
                (setq gps-synced t)))
})

; ---------- Side button via the PMU ----------

; AXP2101 IRQ status 1 (0x49): bit 3 = short press, bit 2 = long press.
; Write 1 to clear.
(def pmu-irq-status1 0x49)
(def pkey-short 0x08)
(def pkey-long 0x04)

; Returns 'short, 'long or nil
(defun button () {
        (var s (bitwise-and (pmu-read pmu-irq-status1) (bitwise-or pkey-short pkey-long)))
        (if (> s 0) (pmu-write pmu-irq-status1 s))
        (cond
            ((> (bitwise-and s pkey-long) 0) 'long)
            ((> (bitwise-and s pkey-short) 0) 'short)
            (t nil))
})

; Drop the press that booted the watch
(pmu-write pmu-irq-status1 (bitwise-or pkey-short pkey-long))

; ---------- Drawing ----------

(defun two (n) (str-from-n n "%02d"))

(defun draw-battery () {
        (var pct (pmu-bat-pct))
        (if (>= pct 0)
            (img-text img 8 206 c-dim 0 font
                (str-join (list (str-from-n pct "%d%% ") (str-from-n (pmu-bat-v) "%.2fV"))))
            (img-text img 8 206 c-dim 0 font "No battery"))
})

(defun draw-clock (tm) {
        (img-clear img)
        (if tm
            {
                (img-text img 56 70 c-text 0 font
                    (str-join (list (two (ix tm 3)) ":" (two (ix tm 4)) ":" (two (ix tm 5)))))
                (img-text img 40 110 c-dim 0 font
                    (str-join (list (str-from-n (ix tm 0) "%d") "-" (two (ix tm 1)) "-" (two (ix tm 2)))))
                (img-text img 64 150 c-dim 0 font (tz-str tz))
            }
            {
                (img-text img 16 80 c-hi 0 font "Clock not set")
                (img-text img 32 120 c-dim 0 font "Hold to set")
            })
        (if gps-synced (img-text img 184 8 c-dim 0 font "GPS"))
        (draw-battery)
        (disp-render img 0 0 colors)
})

; Set mode state: edit holds local (y mo d h mi), field is 0..5
(def edit-tz 0)
(def edit (list 2026 1 1 0 0))
(def field 0)
(def field-names '("UTC offset" "Year" "Month" "Day" "Hour" "Minute"))

(defun field-color (n) (if (= n field) c-hi c-text))

(defun draw-set () {
        (img-clear img)
        (img-text img 8 8 c-dim 0 font "Set time")
        (img-text img 8 40 c-dim 0 font (ix field-names field))
        (img-text img 8 80 (field-color 0) 0 font (tz-str edit-tz))
        (img-text img 8 120 (field-color 1) 0 font (str-from-n (ix edit 0) "%d"))
        (img-text img 80 120 c-dim 0 font "-")
        (img-text img 96 120 (field-color 2) 0 font (two (ix edit 1)))
        (img-text img 128 120 c-dim 0 font "-")
        (img-text img 144 120 (field-color 3) 0 font (two (ix edit 2)))
        (img-text img 8 160 (field-color 4) 0 font (two (ix edit 3)))
        (img-text img 40 160 c-dim 0 font ":")
        (img-text img 56 160 (field-color 5) 0 font (two (ix edit 4)))
        (img-text img 8 206 c-dim 0 font "Tap +1 Hold >")
        (disp-render img 0 0 colors)
})

; ---------- Set mode logic ----------

(defun wrap (v lo hi) (if (> v hi) lo v))

(defun step-field () {
        (var y (ix edit 0))
        (cond
            ((= field 0) (setq edit-tz (if (>= edit-tz 840) -720 (+ edit-tz 30))))
            ((= field 1) (setix edit 0 (wrap (+ y 1) 2025 2099)))
            ((= field 2) (setix edit 1 (wrap (+ (ix edit 1) 1) 1 12)))
            ((= field 3) (setix edit 2 (wrap (+ (ix edit 2) 1) 1 (days-in-month y (ix edit 1)))))
            ((= field 4) (setix edit 3 (wrap (+ (ix edit 3) 1) 0 23)))
            ((= field 5) (setix edit 4 (wrap (+ (ix edit 4) 1) 0 59))))
})

(defun enter-set () {
        (var tm (utc-to-local (rtc-read-utc)))
        (setq edit-tz tz)
        (setq edit (if tm (list (ix tm 0) (ix tm 1) (ix tm 2) (ix tm 3) (ix tm 4))
                (list 2026 1 1 12 0)))
        (setq field 0)
})

(defun save-set () {
        ; Clamp the day in case the month changed after the day was set
        (setix edit 2 {
                (var dim (days-in-month (ix edit 0) (ix edit 1)))
                (if (> (ix edit 2) dim) dim (ix edit 2))
            })
        (tz-set edit-tz)
        (var u (local-to-utc (list (ix edit 0) (ix edit 1) (ix edit 2) (ix edit 3) (ix edit 4) 0)))
        (rtc-set-utc (ix u 0) (ix u 1) (ix u 2) (ix u 3) (ix u 4) 0)
})

; ---------- Power off ----------

(def mode 'clock)
(def last-activity (systime))

(defun power-off () {
        (img-clear img)
        (disp-render img 0 0 colors)
        ; Fails with USB connected, as the PMU stays on. Keep running then.
        (trap (twatch-power-off))
        (gpio-write 45 1)
        (setq last-activity (systime))
})

; ---------- Main loop ----------

(loopwhile t {
        (var b (button))
        (if b (setq last-activity (systime)))

        (if (eq mode 'clock)
            {
                (gps-sync)
                (cond
                    ((eq b 'long) { (enter-set) (setq mode 'set) })
                    ((or (eq b 'short) (> (secs-since last-activity) on-time)) (power-off))
                    (t nil))
                (if (eq mode 'clock) (draw-clock (utc-to-local (rtc-read-utc))))
            }
            {
                (cond
                    ((eq b 'short) (step-field))
                    ((eq b 'long)
                        (if (= field 5)
                            { (save-set) (setq gps-synced nil) (setq mode 'clock) }
                            (setq field (+ field 1))))
                    ((> (secs-since last-activity) set-timeout) (setq mode 'clock))
                    (t nil))
                (if (eq mode 'set) (draw-set))
            })

        (sleep 0.1)
})
