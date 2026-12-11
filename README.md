An [ASTM F3411](https://store.astm.org/f3411-22a.html) and
[DIN EN 4709-002](https://stan-shop.org/en/catalog/item/74958) Remote
ID broadcast for Nordic Semiconductor development boards. It uses
[librid](https://github.com/tuupola/librid) for parsing the messages.
[Drone Remote ID Protocol (DRIP)](https://datatracker.ietf.org/group/drip/documents/)
support is provided by [libdrip](https://github.com/tuupola/libdrip).

## Build

Download the code and make sure are running the SDK shell.

```
$ git clone --recursive https://github.com/tuupola/nrf_rid_broadcast.git
$ cd nrf_rid_broadcast
$ nrfutil sdk-manager toolchain launch --ncs-version v3.5.0-preview4 --shell
(v3.5.0-preview4) host% source ~/ncs/v3.5.0-preview4/zephyr/zephyr-env.sh
(v3.5.0-preview4) host%
```

### XIAO

Board files are correct for [L76K GNSS module for XIAO](https://www.seeedstudio.com/L76K-GNSS-Module-for-Seeed-Studio-XIAO-p-5864.html). If you use any other GNSS make sure UART speed is correct. For flashing you might need these udev rules.

```
$ cat /etc/udev/rules.d/99-seeed-xiao.rules

SUBSYSTEM=="hidraw", ATTRS{idVendor}=="2886", ATTRS{idProduct}=="0068", MODE="0660", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="2886", ATTR{idProduct}=="0068", MODE="0666"
```

[XIAO nRF54LM20A](https://www.seeedstudio.com/Seeed-Studio-XIAO-nRF54LM20A-p-6841.html) also needs recent NCS for building. Build and flash with `west`.

```
(v3.5.0-preview4) host% west build -b xiao_nrf54lm20a/nrf54lm20a/cpuapp --pristine
(v3.5.0-preview4) host% west flash
```

[XIAO nRF52840](https://www.seeedstudio.com/Seeed-XIAO-BLE-nRF52840-p-5201.html)
uses UF2 bootloader. Trigger it by double pressing reset. Then build and
"flash" by copying the firmware to the boot disk.

```
(v3.5.0-preview4) host% west build -b xiao_ble/nrf52840 --pristine
(v3.5.0-preview4) host% cp build/nrf_rid_broadcast/zephyr/zephyr.uf2 /media/user/XIAO-BOOT
```

### Nordic Semiconductor

[nRF93M1-DK](https://www.nordicsemi.com/Products/Development-hardware/nRF93M1-DK)
includes a [nRF54L15](https://www.nordicsemi.com/Products/nRF54L15) SoC which can
run this code.

```
(v3.5.0-preview4) host% west build -b nrf93m1dk/nrf54l15/cpuapp --pristine
(v3.5.0-preview4) host% west flash
```

## License

The example code in this repository is under the MIT No Attribution License
(MIT-0). See [LICENSE](LICENSE) for more information.

The included [librid](https://github.com/tuupola/librid) library is under
the MIT License (MIT). See [librid/LICENSE](components/librid/LICENSE)
for more information.
