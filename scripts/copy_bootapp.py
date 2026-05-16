Import("env")
import shutil
import os

def copy_boot_app0(source, target, env):
    src = os.path.join(
        env.PioPlatform().get_package_dir("framework-arduinoespressif32"),
        "tools", "partitions", "boot_app0.bin"
    )
    dst = os.path.join(env.subst("$BUILD_DIR"), "boot_app0.bin")

    if not os.path.exists(src):
        print(f"ERROR: boot_app0.bin not found at {src}")
        return

    print(f"Copying boot_app0.bin → {dst}")
    shutil.copy(src, dst)

env.AddPostAction("$BUILD_DIR/firmware.bin", copy_boot_app0)
