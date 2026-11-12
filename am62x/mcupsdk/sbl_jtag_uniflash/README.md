# SBL JTAG Uniflash example (AM62x)

## Steps to run the SBL JTAG Uniflash example

1. Build `sbl_jtag_uniflash_stage1` and `sbl_jtag_uniflash_stage2` (`make -s all PROFILE=release` in each stage's `am62x-sk/r5fss0-0_nortos/ti-arm-clang` folder), or import the `example.projectspec` of each stage in CCS.
2. Set the board to DEV boot mode, connect JTAG and open the target configuration in CCS.
3. Load `sbl_jtag_uniflash_stage1.release.out` on `MAIN_Cortex_R5_0_0` and run it. It loads the TIFS firmware and board configuration, then spins in `loop_forever()`. Halt the core and do a CPU reset.
4. Load `sbl_jtag_uniflash_stage2.release.out` on the same core and run it. The JTAG Uniflash menu appears on the CCS console.
5. Choose an option, then enter the file name and the flash offset (hex).
6. Run the two commands printed on the console in the CCS scripting console to load the file, then enter `1` on the CCS console.

## Notes

- The example is developed and tested on the AM62x SK with SDK 12.01.00.31, SysConfig 1.26.2, TI Arm Clang 4.0.5.LTS and CCS 20.3.1.
- The maximum file size is 8 MB.
