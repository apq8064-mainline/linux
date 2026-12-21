# APQ8064 mainline Linux

This tree brings mainline Linux to Qualcomm APQ8064 / MSM8960-family devices.
Development currently includes the Samsung Galaxy S4 I9505 (jflte) and ASUS Nexus 7 (2013, flo).

## Devices

| Device | Codename | Device tree |
| --- | --- | --- |
| Samsung Galaxy S4, I9505 | samsung-jflte | [jflte DTS](arch/arm/boot/dts/qcom/qcom-apq8064-samsung-jflte.dts) |
| ASUS Nexus 7 (2013), Wi-Fi | asus-flo | [flo DTS](arch/arm/boot/dts/qcom/qcom-apq8064-asus-nexus7-flo.dts) |

Please send us a PR for your apq8064/msm8060 device!

## What is being developed

Work in this tree includes for the SOC defaults:

- Display and graphics: MDP4, full Adreno A320 GPU support
- Audio: APQ8064/Tabla machine support, WCD9310, and SLIMbus playback and capture.
- Cameras and video: MSM8960 camera support, jflte camera sensors, and APQ8064 VIDC.
- Connectivity: WCN36xx Wi-Fi & USB.
- Thermals, cpufreq

Basically, once you add a screen driver for your new device, most SOC defaults should work.
No modem support for now.

## Using the kernel

The shared ARM configuration is
[arch/arm/configs/qcom-apq8064_defconfig](arch/arm/configs/qcom-apq8064_defconfig).
For manual builds, start with the kernel's
[build requirements](Documentation/process/changes.rst) and
[Kbuild documentation](Documentation/kbuild/index.rst). The Nura kernel
package uses LLVM with `ARCH=arm` and `LLVM=1`.

You also get some packages for Nura:

- `device/testing/linux-postmarketos-qcom-apq8064/`: kernel package, pinned
  kernel revision, and distribution configuration.
- `device/testing/device-samsung-jflte/` and
  `device/testing/device-asus-flo/`: device integration and boot image settings.
- `device/testing/firmware-samsung-jflte/`: jflte firmware packaging and extraction.

## Reporting problems and contributing

Include the device model and variant, kernel commit, kernel configuration,
bootloader, firmware and userland versions, reproduction steps, and relevant
kernel logs. 

Keep changes small and focused. Separate diagnostic logging from functional
fixes, and describe the hardware behavior that motivates each change. Device
configuration changes should stay consistent with the Nura kernel
configuration. Generated package patches should come from Git commits.

The existing kernel documentation remains available in [Documentation/](Documentation/).
