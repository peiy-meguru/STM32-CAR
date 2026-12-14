"""Read a stopped vehicle's SRAM or ELOG via OpenOCD and a matching ELF."""
import argparse
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lab"))
from trail_lab.codec import decode, save, STEP_TAGS


def symbol(nm, image, key):
    lines = subprocess.check_output([nm, image], text=True).splitlines()
    addresses = [int(line.split()[0], 16) for line in lines if line.endswith(" " + key)]
    if len(addresses) != 1 or not 0x20000000 <= addresses[0] < 0x20010000:
        raise ValueError(f"missing RAM symbol: {key}")
    return addresses[0]


def quoted(image):
    name = image.resolve(strict=True).as_posix()
    if any(c in name for c in "{}\r\n"):
        raise ValueError("unsupported ELF path")
    return "{" + name + "}"


def transfer_script(base):
    # Work inside a fresh output directory. Only integer addresses are interpolated.
    return f"""
proc word {{addr}} {{ return [lindex [read_memory $addr 32 1] 0] }}
proc await {{addr expected}} {{
    for {{set i 0}} {{$i < 300}} {{incr i}} {{
        if {{[word $addr] == $expected}} {{ return }}
        if {{[word {base}] > 1}} {{ error "ELOG unavailable" }}
        sleep 50
    }}
    error "mailbox timeout"
}}
await {base} 1
set total [word {base+4}]
if {{$total > 1048320 || $total % 80}} {{ error "bad ELOG size" }}
for {{set i 1}} {{$total > 0}} {{incr i}} {{
    mww {base+8} $i
    await {base+12} $i
    set n [word {base+16}]
    if {{$n != ($total > 24000 ? 24000 : $total)}} {{ error "short block" }}
    dump_image block-$i.bin {base+20} $n
    set total [expr {{$total - $n}}]
}}
shutdown
"""

def capture(image, output, mode, restore, openocd, nm):
    flash = mode == "flash"
    image = image.resolve(strict=True)
    if flash:
        if image.name != "export.elf" or not restore or restore.suffix != ".elf":
            raise ValueError("flash capture needs export.elf and --restore APP.elf")
        application = quoted(restore)
        if not restore.is_file() or image.samefile(restore):
            raise ValueError("select the original application for restoration")
    base = symbol(nm, image, "trail_export" if flash else "trail_ring")
    if base + (24020 if flash else 38912) > 0x20010000:
        raise ValueError("symbol extends beyond SRAM")
    output.mkdir(parents=True, exist_ok=False)

    def run(*commands):
        subprocess.run([openocd, "-f", "interface/stlink.cfg", "-f", "target/stm32f1x.cfg",
                        *commands], cwd=output, check=True, timeout=180)

    if flash:
        (output / "transfer.tcl").write_text(transfer_script(base), encoding="ascii")
        # Restoration must also run after a timeout or a failed verification.
        exporter = quoted(image)
        try:
            run("-c", f"program {exporter} verify reset exit")
            run("-c", "init", "-f", "transfer.tcl")
        finally:
            run("-c", f"program {application} verify reset exit")
        blocks = sorted(output.glob("block-*.bin"), key=lambda p: int(p.stem.split("-")[1]))
        data = b"".join(p.read_bytes() for p in blocks)
        (output / "flash.bin").write_bytes(data)
    else:
        run("-c", f"init; halt; dump_image ram.bin {base} 38912; resume; shutdown")
        data = (output / "ram.bin").read_bytes()
    rows = decode(data, mode)
    save(output / "history.csv", rows)
    if rows[-1]["format_tag"] in STEP_TAGS:
        start = rows[-1]["run_start"]
        save(output / "latest-step.csv", [r for r in rows if r["run_start"] == start
                                           and r["format_tag"] in STEP_TAGS])
    return len(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("ram", "flash"))
    parser.add_argument("image", type=Path)
    parser.add_argument("output", type=Path, help="new directory; existing paths are refused")
    parser.add_argument("--restore", type=Path)
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--volts", required=True, type=float, help="measured target voltage")
    parser.add_argument("--wheels-raised", action="store_true", required=True)
    args = parser.parse_args()
    if not 3.0 <= args.volts <= 3.6:
        parser.error("check target supply")
    try:
        count = capture(args.image, args.output, args.mode, args.restore, args.openocd, args.nm)
        print(f"{count} committed samples")
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, f"Capture failed: {error}. Check the running image and heartbeat.\n")


if __name__ == "__main__":
    main()
