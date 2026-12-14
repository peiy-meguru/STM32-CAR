#!/usr/bin/env bash
set -euo pipefail

image=
volts=
wheels_raised=false
openocd=openocd
fail() { echo "$*" >&2; exit 2; }

while (($#)); do
    case $1 in
        -h|--help)
            echo 'Usage: flash.sh --image FILE.elf --measured-volts VOLTS --wheels-raised [--openocd PROGRAM]'
            exit 0 ;;
        --image) image=${2:?Missing ELF image}; shift ;;
        --measured-volts) volts=${2:?Missing measured voltage}; shift ;;
        --wheels-raised) wheels_raised=true ;;
        --openocd) openocd=${2:?Missing OpenOCD executable}; shift ;;
        *) fail "Unknown option: $1" ;;
    esac
    shift
done

[[ $wheels_raised == true ]] || fail 'Raise the wheels before programming'
# Compare decimal digits directly so rounding cannot admit values above 3.6 V.
[[ $volts =~ ^0*3([.]([0-5][0-9]*|60*))?$ ]] || fail 'Expected a measured voltage from 3.0 to 3.6 V'
[[ -f $image ]] || fail 'Expected a local ELF image'
# Preserve newlines when resolving links and reject Tcl delimiters in the final path.
IFS= read -r -d '' file < <(realpath -ze -- "$image") || fail 'Cannot resolve image'
[[ ${file,,} == *.elf ]] || fail 'Expected a local ELF image'
case $file in
    *'{'*|*'}'*|*$'\r'*|*$'\n'*) fail 'Expected a local ELF image' ;;
esac

"$openocd" -f interface/stlink.cfg -f target/stm32f1x.cfg -c "program {$file} verify reset exit"
echo 'Check heartbeat, display and diagnostic flags after reset.'
