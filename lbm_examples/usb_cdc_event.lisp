(def buf (bufcreate 512))

(event-register-handler (self))
(event-enable 'event-usb-cdc-rx)

(loopwhile t {
    (recv (event-usb-cdc-rx t))

    (var len (usb-cdc-read buf))
    (var pos 0)

    (loopwhile (< pos len) {
        (var left (- len pos))
        (var sent (usb-cdc-write buf pos left))
        (setq pos (+ pos sent))

        (if (= sent 0)
            (sleep 0.001)
        )
    })
})
