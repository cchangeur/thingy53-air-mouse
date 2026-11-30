# Thingy53 Air Mouse

Turn a Nordic Thingy:53 into a Bluetooth LE mouse. Aim with your wrist and use one button to click, drag and navigate.

## Controls

At power-on, keep the board still for one second to calibrate. Pair **Thingy53 Air Mouse** in Bluetooth settings. A green LED means ready.

Hold it flat with **SW3 facing up** and **USB-C pointing toward the screen**.

| Action | Gesture |
| --- | --- |
| Move the pointer | Pivot USB-C left or right. Lift the USB-C edge to move up, lower it to move down. |
| Left-click | Tap SW3. |
| Drag | Hold SW3, move the pointer, then release to drop. |
| Right-click | Hold SW3 still for at least 1 second and release before 10 seconds. |
| Back / Forward | Hold SW3 and lower the left edge for Back or the right edge for Forward. Tilt at least 15° and return to level before repeating. |
| Pair another host | Hold SW3 nearly still for 10 seconds until the LED blinks blue. A drag or significant movement cancels pairing for that hold. |

![Top view with USB-C toward the screen. With SW3 held, lower the left edge to go back or the right edge to go forward.](docs/gestures.svg)

By default, the mouse remembers up to eight hosts and connects to one at a time. Paired hosts get 10 seconds to reconnect before pairing opens to other devices. Restart to cancel manual pairing. With the cover off, holding SW2 for 3 seconds also opens pairing.

Battery level is available over Bluetooth. The LED starts pulsing red at 20% charge or below.

The status LED adjusts to ambient light between 1% and 6% PWM duty. It uses a dim 2% setting at startup or when the light sensor cannot be read.

## Build and flash

Install **nRF Connect SDK v3.2.4** and its toolchain. In the SDK terminal, run this from the SDK workspace and set `-s` to your checkout. [SDK installation guide](https://academy.nordicsemi.com/courses/nrf-connect-sdk-fundamentals/lessons/lesson-1-nrf-connect-sdk-introduction/topic/exercise-1-1/)

```sh
west build --sysbuild -b thingy53/nrf5340/cpuapp \
  -s /path/to/thingy53-air-mouse -d build/air-mouse
```

Connect a USB data cable. Switch **SW1 off**, hold **SW2**, switch **SW1 on**, then release **SW2**. Replace `YOUR_SERIAL` with the number listed for **Bootloader Thingy:53**.

```sh
nrfutil install device
nrfutil device list --traits mcuBoot
```

When the board already runs Air Mouse, update the application with `zephyr.signed.hex`. Replace `YOUR_CHECKOUT_NAME` with the name of the directory you passed to `west build -s`.

```sh
nrfutil device program --serial-number YOUR_SERIAL \
  --firmware build/air-mouse/YOUR_CHECKOUT_NAME/zephyr/zephyr.signed.hex
```

For initial installation, `dfu_application.zip` contains both the application and its HCI IPC radio. Use a package whose radio image is compatible with the board's network bootloader.

### USB troubleshooting

If `Bootloader Thingy:53` is missing, try another USB data cable plugged directly into your computer. Repeat the SW2 power-on sequence and run `nrfutil device list --traits mcuBoot` again.

Use the official Thingy:53 image to restore the stock firmware over USB. [Nordic recovery guide](https://docs.nordicsemi.com/r/bundle/nrf-connect-for-desktop/page/app/pc-nrfconnect-programmer/programming_thingy.html)

## Contributing

Pull requests are welcome.

## License

Project source code is licensed under the [GNU General Public License v3.0](LICENSE).

The build links the SDK's HID service and BH1749 sensor driver under the [Nordic 5-Clause License](https://github.com/nrfconnect/sdk-nrf/blob/v3.2.4/LICENSE).

Copyright © 2026 cchangeur and contributors.
