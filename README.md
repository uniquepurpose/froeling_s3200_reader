# froeling_s3200_reader

## Installation on a Raspberry Pi 1B

```
apt install python3-serial python3-paho-mqtt
install -m 755 froeling.py        /usr/local/bin/froeling.py
install -m 600 froeling.default   /etc/default/froeling
install -m 644 froeling.service   /etc/systemd/system/froeling.service
mkdir -p /etc/systemd/journald.conf.d
install -m 644 journald-froeling.conf /etc/systemd/journald.conf.d/10-sdcard.conf
systemctl restart systemd-journald

nano /etc/default/froeling        # Broker, Benutzer, Passwort, Port eintragen
systemctl daemon-reload
systemctl enable --now froeling
journalctl -u froeling -f
```
