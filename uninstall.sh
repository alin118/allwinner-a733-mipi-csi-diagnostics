#!/bin/bash
# Откат установки: возвращает оригинальные модули и список оверлеев.
# Запуск: sudo bash uninstall.sh
set -e
cd "$(dirname "$0")"
[ "$(id -u)" = 0 ] || { echo "Запустите через sudo: sudo bash uninstall.sh"; exit 1; }
K=$(uname -r)
D=/lib/modules/$K/kernel/bsp/drivers/vin
for dst in "$D/vin_io.ko" "$D/vin_v4l2.ko" "$D/modules/sensor/imx219.ko"; do
  if [ -e "$dst.orig_vin" ]; then cp "$dst.orig_vin" "$dst"; echo "восстановлен $dst"
  else echo "нет $dst.orig_vin, пропуск"; fi
done
O=/boot/dtb/allwinner/overlay
E=/boot/orangepiEnv.txt
if [ -e "$E.orig_vin" ]; then cp "$E.orig_vin" "$E"; echo "восстановлен $E"
else echo "нет $E.orig_vin: уберите вручную из строки overlays= имена fix-miphy fix-resets imx219-v48 vinc-online0-v54 vinc8-offline vind-iommus-v52"; fi
for f in dtbo/*.dtbo; do rm -f "$O/$(basename "$f")"; done
depmod -a
echo "Готово. Перезагрузите плату. Файлы selftest.sh и v4lview в домашнем каталоге можно удалить."
