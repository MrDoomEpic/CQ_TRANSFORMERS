#!/bin/sh
# busybox udhcpc event script: configure the interface, default route, DNS.

[ -z "$1" ] && exit 1

case "$1" in
    deconfig)
        ip addr flush dev "$interface"
        ip link set "$interface" up
        ;;
    renew|bound)
        # Only when the address changes: flushing it on a renewal breaks
        # every open connection over this interface (ssh, Zenoh).
        cur=$(ip -4 addr show dev "$interface" | sed -n 's/.*inet \([0-9.]*\/[0-9]*\).*/\1/p' | head -n 1)
        if [ "$cur" != "$ip/${mask:-24}" ]; then
            ip addr flush dev "$interface"
            ip addr add "$ip/${mask:-24}" broadcast "${broadcast:-+}" dev "$interface"
        fi
        if [ -n "$router" ]; then
            while ip route del default dev "$interface" 2>/dev/null; do :; done
            for gw in $router; do
                ip route add default via "$gw" dev "$interface" metric "${METRIC:-0}"
            done
        fi
        if [ -n "$dns" ]; then
            : > /etc/resolv.conf
            for ns in $dns; do
                echo "nameserver $ns" >> /etc/resolv.conf
            done
        fi
        logger -t udhcpc "$interface: $ip"
        # WiFi transmit power cap (/etc/conf.d/wifi): only takes effect once
        # the link is up, so here, after every (re)association.
        if [ "$interface" = wlan0 ] && [ -f /etc/conf.d/wifi ]; then
            . /etc/conf.d/wifi
            if [ -n "${WIFI_TXPOWER_MBM:-}" ]; then
                iw dev wlan0 set txpower limit "$WIFI_TXPOWER_MBM" \
                    && logger -t wifi "wlan0 transmit power limited to $((WIFI_TXPOWER_MBM / 100)) dBm" \
                    || logger -t wifi "could not limit the wlan0 transmit power"
            fi
        fi
        ;;
esac
exit 0
