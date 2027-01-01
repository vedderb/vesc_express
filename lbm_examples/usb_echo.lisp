(def use-cdc nil)
(def use-boot (eq (sysinfo 'hw-name) "Devkit C3"))

(def rx (if use-cdc usb-cdc-read usb-read))
(def tx (if use-cdc usb-cdc-write usb-write))
(def buf (bufcreate 128))
(def len 0)
(def pos 0)

(if use-boot
    (gpio-configure 9 'pin-mode-in-pu)
)

(if (not use-cdc) {
    (sleep 0.2)
    (usb-use-vesc nil)
})

(loopwhile (or (not use-boot) (= (gpio-read 9) 1)) {
    (if (= pos len) {
        (setq len (rx buf))
        (setq pos 0)
    })

    (var left (- len pos))
    (var sent (tx buf pos left))
    (setq pos (+ pos sent))

    (if (= sent 0)
        (sleep 0.001)
    )
})

(if (not use-cdc)
    (usb-use-vesc t)
)
