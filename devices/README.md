# Device packages

These are copies of the Nura device packages. Copy a package directory into
`device/testing/` in your ports checkout, or take individual files for another
distribution. The `APKBUILD` files describe dependencies and installation paths.

| Package | Contents |
| --- | --- |
| [device-samsung-jflte](device-samsung-jflte/) | Galaxy S4 I9505 boot configuration, ALSA UCM, camera configuration, and desktop integration |
| [device-asus-flo](device-asus-flo/) | Nexus 7 (2013) boot configuration, ALSA UCM, and device integration |
| [firmware-samsung-jflte](firmware-samsung-jflte/) | Firmware download and extraction recipe; no firmware binaries included |

The kernel package `linux-postmarketos-qcom-apq8064` and other dependencies come
from your ports checkout. These copies do not automatically follow changes there.

For another distribution, use each package's `APKBUILD` as the installation map.
For example, `ucm/` files go under
`/usr/share/alsa/ucm2/conf.d/apq8064-tabla/`. Choose the files for your device:
the two devices use the same UCM filenames but have different routing configuration.
PipeWire and WirePlumber services must also be enabled for the packaged audio setup.
Desktop and OpenRC integration can be adapted to your environment.

The device packages declare MIT licensing; the firmware recipe declares
proprietary licensing for its downloaded firmware. Preserve the original
attribution and check the relevant licenses when redistributing files.
