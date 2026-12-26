"""Check actual native yaw, not just completion or reference angles, on level ground."""
import math
import subprocess
import sys


def main(binary, key, profile):
    target = {"Z": 30, "C": -30, "A": 90, "D": -90}[key]
    output = subprocess.check_output([binary, "--replay", "--keys", key, "--turn-profile", profile], text=True)
    print(output)
    fields = dict(item.split("=", 1) for item in output.split() if "=" in item)
    if float(fields["target_yaw_deg"]) != target or float(fields["turn_round_deg"]) != int(profile):
        raise ValueError("turn target changed")
    if fields["completed_swings"] != ",".join([str(abs(target) // int(profile))] * 4):
        raise ValueError("wrong number of swings")
    yaw = float(fields["final_yaw_deg"])
    if not math.isfinite(yaw) or abs(yaw - target) > (1.0 if profile == "30" else 3.0):
        raise ValueError("native yaw missed the profile tolerance")
    trim = float(fields["max_j1_trim_deg"])
    valid_trim = 0 < trim <= 4.5 if profile == "30" else trim == 0
    if not valid_trim or float(fields["grounded_body_drift"]) != 0:
        raise ValueError("trim or stationary-grounded invariant violated")


if __name__ == "__main__":
    main(*sys.argv[1:])
