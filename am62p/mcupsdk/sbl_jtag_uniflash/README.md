# SBL JTAG Uniflash example (AM62P)

## Steps to run the SBL JTAG Uniflash example

1. Build `sbl_jtag_uniflash` (`make -s all PROFILE=release` in the `am62px-sk/wkup-r5fss0-0_freertos/ti-arm-clang` folder), or import the `example.projectspec` in CCS.
2. Set the board to DEV boot mode, connect JTAG and open the target configuration in CCS.
3. Load `sbl_jtag_uniflash.release.out` on `WKUP_R5FSS0_0` and run it. It loads the TIFS firmware and board configuration, initializes DDR and opens the flash. The JTAG Uniflash menu appears on the CCS console.
4. Choose an option, then enter the file name and the flash offset (hex).
5. Run the two commands printed on the console in the CCS scripting console to load the file, then enter `1` on the CCS console.

## Notes

- The example is developed and tested on the AM62P SK with SDK 12.01.00.28, SysConfig 1.26.2, TI Arm Clang 4.0.5.LTS and CCS 20.3.1.
- The maximum file size is 8 MB.
