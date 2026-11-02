# SBL JTAG Uniflash example (AM62Ax)

## Steps to run the SBL JTAG Uniflash example

1. Build `sbl_jtag_uniflash` (`make -s all PROFILE=release` in the `am62ax-sk/r5fss0-0_freertos/ti-arm-clang` folder), or import the `example.projectspec` in CCS.
2. Set the board to DEV boot mode, connect JTAG and open the target configuration in CCS.
3. Load `sbl_jtag_uniflash.release.out` on `WKUP_R5FSS0_0` and run it. It loads the TIFS firmware and board configuration, initializes DDR and opens the flash. The JTAG Uniflash menu appears on the CCS console.
4. Choose an option, then enter the file name and the flash offset (hex).
5. Run the two commands printed on the console in the CCS scripting console to load the file, then enter `1` on the CCS console.

## Notes

- The example is developed and tested on the AM62Ax SK with SDK 11.01.00.16, SysConfig 1.24.0 and TI Arm Clang 4.0.1.LTS.
- The maximum file size is 8 MB.
