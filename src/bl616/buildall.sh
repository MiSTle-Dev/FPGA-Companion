#!/bin/bash

set -e

# Create buildall directory if it doesn't exist
mkdir -p buildall
rm -f buildall/*

# List of boards to build
boards=("m0sdock" "nano20k" "nano20k_v3923" "console60k" "mega60k" "mega138kpro" "primer25k" "mini20k_bl618")
if (( $# > 0 )); then
    boards=("$@")
fi

for b in "${boards[@]}"; do
    echo "Building for board: $b"

    # Clean previous build
    make clean

    # Set board environment variable and build
    export TANG_BOARD="$b"
    make

    if [ $? -eq 0 ]; then
        echo "Build successful for $b"

        # Copy and rename the binary files
        cp -f build/build_out/fpga_companion_bl616.bin "buildall/fpga_companion_${b}.bin"

        # Flash INI handling
        partner_file=
        firmware_address=0x40000
        flash_config="buildall/flash_${b}.ini"
        case "$b" in
                mini20k_bl618)
                    firmware_address=0x0
                    flash_config=buildall/flash_mini20k_bl618_cfg.ini
                    ;;
                m0sdock)
                    firmware_address=0x0
                    flash_config=buildall/flash_m0sdock_cfg.ini
                    ;;
                console60k)
                    partner_file=bl616_fpga_partner_Console.bin
                    firmware_address=0x40000
                    ;;
                nano20k|nano20k_v3923)
                    partner_file=tang_debugger_nano20k_tangdbg-v1.0_full.bin
                    firmware_address=0x130000
                    ;;
                mega60k)
                    partner_file=bl616_fpga_partner_NeoDock.bin
                    #partner_file=tang_debugger_neodock_tangdbg-v1.0_full.bin
                    firmware_address=0x40000
                    ;;
                mega138kpro)
                    partner_file=tang_debugger_mega138kpro_tangdbg-v1.0_full.bin
                    firmware_address=0x130000
                    ;;
                primer25k)
                    partner_file=tang_debugger_primer25k_tangdbg-v1.0_full.bin
                    firmware_address=0x130000
                    ;;
                *)
                    echo "No flash configuration for $b" >&2
                    exit 1
                    ;;
        esac
        official_section_filter=
        if [ -n "$partner_file" ]; then
            cp -f "bl616_fpga_partner/$partner_file" buildall/
        else
            official_section_filter='/^\[FW\]$/,/^$/d'
        fi
        sed \
            -e "$official_section_filter" \
            -e "s/bl616_fpga_partner.bin/${partner_file}/g" \
            -e "s/fpga_companion.bin/fpga_companion_${b}.bin/g" \
            -e "s/address = 0x40000/address = ${firmware_address}/" \
            flash.ini > "$flash_config"

    else
        echo "Build failed for $b"
    fi

done

echo
echo "Contents of buildall directory:"
ls -1 buildall/

