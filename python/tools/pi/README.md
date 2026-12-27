# Pi system files

Files installed on Roz's Pi outside `roz-py/`. They're kept here so a rebuilt SD card can get them back.

## WiFi watcher

At some power-ups, the Pi Zero 2 W's WiFi chip comes up bad. It scans fine, but every join times
out at authentication, on all three Deco nodes, for minutes or for good. Turning off the Deco's
Fast Roaming didn't help, and neither did asking wpa_supplicant to try again. Reloading the
driver does: on 2026-12-26 a bad boot joined 6 s after a reload at 47 s. The same evening the
chip stuck while Roz was running, when the Deco restarted its WiFi after a settings change.

- `roz-wifi-watch` logs wpa_supplicant's wlan0 events to the journal, with the tag `roz-wifi`. When
  WiFi has been down for 45 s, after boot or after a drop, it reloads `brcmfmac`. It tries again
  every 60 s, and after 3 reloads in a row every 5 minutes.
- `roz-wifi-watch.service` starts the watcher at boot.
- `roz-sync.conf` makes journald save the log every 10 s, so a boot that's power-cut keeps its log.

Installing:

    sudo install -m755 roz-wifi-watch /usr/local/bin/
    sudo cp roz-wifi-watch.service /etc/systemd/system/
    sudo mkdir -p /etc/systemd/journald.conf.d && sudo cp roz-sync.conf /etc/systemd/journald.conf.d/
    sudo systemctl daemon-reload && sudo systemctl enable --now roz-wifi-watch
    sudo systemctl restart systemd-journald

Reading a boot's log: `journalctl -b -t roz-wifi` (`-b -1` for the boot before).
