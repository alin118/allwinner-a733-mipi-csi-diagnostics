#!/bin/bash
# Установка драйвера камер IMX219 (Orange Pi Zero 3W, A733).
# Запуск: sudo bash install.sh   (права на исполнение не нужны)
set -e
cd "$(dirname "$0")"
[ "$(id -u)" = 0 ] || { echo "Запустите через sudo: sudo bash install.sh"; exit 1; }
K=$(uname -r)
[ "$K" = "6.6.98-sun60iw2" ] || { echo "Ядро $K, нужно 6.6.98-sun60iw2: модули не подойдут"; exit 1; }
D=/lib/modules/$K/kernel/bsp/drivers/vin

# 1. Модули (оригиналы сохраняются как *.orig_vin)
for m in "vin_io.ko:$D/vin_io.ko" "vin_v4l2.ko:$D/vin_v4l2.ko" "imx219.ko:$D/modules/sensor/imx219.ko"; do
  src=ko/${m%%:*}; dst=${m#*:}
  [ -e "$dst" ] || { echo "нет $dst (другой образ системы?)"; exit 1; }
  [ -e "$dst.orig_vin" ] || cp "$dst" "$dst.orig_vin"
  cp "$src" "$dst"; echo "установлен $dst"
done

# 2. Оверлеи device tree
O=/boot/dtb/allwinner/overlay
E=/boot/orangepiEnv.txt
[ -d "$O" ] || { echo "нет каталога $O (другой образ системы?)"; exit 1; }
[ -f "$E" ] || { echo "нет файла $E (другой образ системы?)"; exit 1; }
[ -e "$E.orig_vin" ] || cp "$E" "$E.orig_vin"
# если есть исходник оверлея второй камеры - пересобрать его (иначе берётся готовый из dtbo/)
if [ -f dts/sun60i-a733-vinc8-offline.dts ] && command -v dtc >/dev/null; then
  dtc -I dts -O dtb -o dtbo/sun60i-a733-vinc8-offline.dtbo dts/sun60i-a733-vinc8-offline.dts 2>/dev/null || true
fi
for f in dtbo/*.dtbo; do
  cp "$f" "$O"/
  n=$(basename "$f" .dtbo); n=${n#sun60i-a733-}
  if ! grep -qw "$n" "$E"; then
    if grep -q '^overlays=' "$E"; then sed -i "/^overlays=/ s/\$/ $n/" "$E"
    else echo "overlays=$n" >> "$E"; fi
  fi
done
depmod -a

# 3. Утилиты (в домашний каталог пользователя)
H=${SUDO_USER:+/home/$SUDO_USER}; H=${H:-/home/orangepi}
cp tools/selftest.sh "$H"/selftest.sh; chmod +x "$H/selftest.sh"
if command -v gcc >/dev/null; then
  gcc -O2 -w -o "$H/v4lview" tools/v4lview.c -lm || echo "v4lview не собрался (нужен только для просмотра на HDMI)"
else
  echo "gcc не найден: v4lview не собран (нужен только для просмотра на HDMI)"
fi
[ -n "$SUDO_USER" ] && chown "$SUDO_USER" "$H/selftest.sh" "$H/v4lview" 2>/dev/null || true
echo "Готово. Перезагрузите плату, затем:"
echo "  sudo $H/selftest.sh"
echo "  sudo $H/v4lview /dev/video0 /dev/video8"
