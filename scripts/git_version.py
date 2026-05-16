Import("env")
import subprocess

def get_git_version():
    try:
        version = subprocess.check_output(
            ["git", "describe", "--tags", "--dirty", "--always"]
        ).decode().strip()
        return version
    except:
        return "unknown"

version = get_git_version()

# Optional: strip leading 'v'
if version.startswith("v"):
    version = version[1:]

env.Append(CPPDEFINES=[("FW_VERSION", '\\"%s\\"' % version)])
