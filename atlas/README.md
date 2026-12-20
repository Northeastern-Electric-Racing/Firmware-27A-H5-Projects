# Atlas CAN bootloader

CAN bootloader with per-ECU configuration, firmware verification, and software
swap/rollback. All ECU builds use one bootloader implementation and memory layout.
CAN IDs and frame formats come from Odyssey-Definitions `can-bootloader/ecus.json`
at build time, via firmware-rs `can-bootloader-config`.

## Build and flash

1. From inside the `atlas/` project folder, select an `stm32h563zi` ECU from Odyssey-Definitions [`ecus.json`](https://github.com/Northeastern-Electric-Racing/Odyssey-Definitions/blob/main/can-bootloader/ecus.json).

2. Build the bootloader:

   ```sh
   BOOTLOADER_ECU=<ecu> cargo build --release
   ```

3. Download the bootloader:

   ```sh
   BOOTLOADER_ECU=<ecu> cargo download
   ```

   Use `BOOTLOADER_ECU=<ecu> cargo run --release` to flash and view probe logs instead.

Use the same `ecus.json` on the flashing host.

Probe-rs can still flash applications normally over the debug probe.
Flash Atlas first, then the application linked with the shared application layout.
Do not perform a full-chip erase when updating the application, since it also removes Atlas.

## Memory layout

Atlas's `memory.x` divides flash into these regions:

- `FLASH`: the bootloader.
- `ACTIVE`: the running application.
- `DFU`: the new firmware received over CAN, staged until activation swaps it into `ACTIVE`.
- `BOOTLOADER_STATE`: boot and update flags shared by Atlas and the application.

## Update flow

1. Firmware updates begin with a CAN boot-entry request sent to the running application.
2. Boot-control records the request in flash and resets the MCU. The bootloader
   clears the request and stays in update mode.
3. The host transfers the new firmware into DFU storage, leaving the current
   application intact. The bootloader verifies the image's CRC and startup addresses.
4. The host requests activation. The bootloader records the pending update,
   acknowledges the command over CAN, and resets.
5. The bootloader swaps the new image into the application region and starts it.
   The application confirms startup through boot-control; otherwise, the bootloader
   rolls back to the previous image on a subsequent reset.

If communication stops before activation, the bootloader stays in update mode.
Resetting the MCU starts the existing valid application, provided the entry request
was cleared successfully. If no valid application exists, the bootloader stays in
update mode to receive firmware. On normal boots without an update request, the
bootloader starts the valid application immediately.

## Application integration and flashing over CAN

Applications use `boot-control` from firmware-rs for boot confirmation, CAN bootloader
entry, and the shared application memory layout. See the
[boot-control README](https://github.com/Northeastern-Electric-Racing/firmware-rs/blob/develop/platform/boot-control/README.md).

Flash applications over CAN with the
[can-flash-cli](https://github.com/Northeastern-Electric-Racing/firmware-rs/blob/develop/utilities/can-flash-cli/README.md).

## Adding an ECU

Add the ECU to Odyssey-Definitions [`ecus.json`](https://github.com/Northeastern-Electric-Racing/Odyssey-Definitions/blob/main/can-bootloader/ecus.json) with `"mcu": "stm32h563zi"` and its boot-entry definition in [`ajax.json`](https://github.com/Northeastern-Electric-Racing/Odyssey-Definitions/blob/main/can-messages/ajax.json), then update the
config dependency.
