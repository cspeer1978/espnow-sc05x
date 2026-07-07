# merge_firmware.py  --  PlatformIO post-build hook for the S3-Nano receiver.
# Produces a single flash-at-0x0 image: .pio/build/<env>/firmware.factory.bin
# Enable by adding this line under [env:esp32-s3-nano] in platformio.ini:
#     extra_scripts = post:merge_firmware.py

Import("env")

board   = env.BoardConfig()
mcu     = board.get("build.mcu", "esp32s3")

def merge_bin(source, target, env):
    import os
    build_dir = env.subst("$BUILD_DIR")
    prog      = env.subst("$PROGNAME")
    out       = os.path.join(build_dir, "firmware.factory.bin")

    # Gather the images PlatformIO would normally flash at their offsets,
    # then append the app image at its offset.
    flash_images = env.Flatten(env.get("FLASH_EXTRA_IMAGES", []))
    app_offset   = env.get("ESP32_APP_OFFSET", "0x10000")
    app_bin      = os.path.join(build_dir, prog + ".bin")

    cmd = [
        "$PYTHONEXE", "$OBJCOPY", "--chip", mcu, "merge-bin",
        "-o", out,
        "--flash-mode", board.get("build.flash_mode", "qio"),
        "--flash-size", board.get("upload.flash_size", "16MB"),
    ]
    # offset/file pairs
    for off, img in zip(flash_images[0::2], flash_images[1::2]):
        cmd += [str(off), str(img)]
    cmd += [str(app_offset), app_bin]

    env.Execute(" ".join('"%s"' % c if " " in str(c) else str(c) for c in cmd))
    print("Merged flash-at-0x0 image -> %s" % out)

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
