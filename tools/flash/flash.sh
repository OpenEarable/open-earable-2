#!/bin/bash

# Never continue after a failed backup, flash or reset step.
set -e

# Default parameters
CLOCKSPEED=8000
CHIP=NRF53
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD_DIR=

# Function to show usage
show_usage() {
    echo "Usage: $0 --snr <serial_number> --build <dir> [--left|--right] [--standalone] [--hw x.y.z]"
    echo "  --snr: Device serial number (required)"
    echo "  --build, --build-dir: Build directory to flash, e.g. build_fota or build, absolute"
    echo "           or relative to the repository (required)"
    echo "  --left: Flash left earable configuration"
    echo "  --right: Flash right earable configuration"
    echo "  --standalone: Configure device for standalone mode"
    echo "  --hw: Set hardware version (format: x.y.z, e.g., 2.0.0)"
    exit 1
}

# Parse arguments
while [[ "$#" -gt 0 ]]; do
    case $1 in
        --snr) SNR="$2"; shift ;;
        --build|--build-dir) BUILD_DIR="$2"; shift ;;
        --left) LEFT=true ;;
        --right) RIGHT=true ;;
        --standalone) STANDALONE=true ;;
        --hw) HW_VERSION="$2"; shift ;;
        *) show_usage ;;
    esac
    shift
done

# Check if SNR is provided
if [ -z "$SNR" ]; then
    echo "Error: Serial number (--snr) is required"
    show_usage
fi

# Validate serial number is numeric
if ! [[ "$SNR" =~ ^[0-9]+$ ]]; then
    echo "Error: Serial number must be numeric"
    exit 1
fi

# Check if the build directory is provided
if [ -z "$BUILD_DIR" ]; then
    echo "Error: Build directory (--build) is required"
    show_usage
fi
case "$BUILD_DIR" in
    /*) ;;
    *) BUILD_DIR="$REPO_ROOT/$BUILD_DIR" ;;
esac

# Check if --hw is used without --left or --right
if [ -n "$HW_VERSION" ] && [ -z "$LEFT" ] && [ -z "$RIGHT" ]; then
    echo "Error: --hw can only be used with --left or --right"
    show_usage
fi

# Set default hardware version if --left or --right is specified without --hw
if [ -n "$LEFT" ] || [ -n "$RIGHT" ]; then
    if [ -z "$HW_VERSION" ]; then
        HW_VERSION="2.0.0"
        echo "No hardware version specified, using default: $HW_VERSION"
    fi
fi

# Validate hardware version format if provided
if [ -n "$HW_VERSION" ]; then
    if ! [[ "$HW_VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
        echo "Error: Hardware version must be in format x.y.z (e.g., 2.0.0)"
        exit 1
    fi
    
    # Extract version components
    IFS='.' read -r HW_MAJOR HW_MINOR HW_PATCH <<< "$HW_VERSION"
    
    # Validate each component is within uint8_t range (0-255)
    if [ "$HW_MAJOR" -gt 255 ] || [ "$HW_MINOR" -gt 255 ] || [ "$HW_PATCH" -gt 255 ]; then
        echo "Error: Each version component must be between 0 and 255"
        exit 1
    fi
    
    # Calculate uint32_t value: (major << 16) | (minor << 8) | patch
    HW_VALUE=$(printf "0x%02X%02X%02X00" $HW_MAJOR $HW_MINOR $HW_PATCH)
fi

# Check if standalone was specified without left/right
if [ "$STANDALONE" == true ] && [ -z "$LEFT" ] && [ -z "$RIGHT" ]; then
    echo "Error: --standalone can only be used with --left or --right"
    show_usage
fi

NEW_NET_HEX="$BUILD_DIR/merged_openearable_v2_nrf5340_cpunet.hex"
NEW_APP_HEX="$BUILD_DIR/merged_openearable_v2_nrf5340_cpuapp.hex"
LEGACY_NET_HEX="$BUILD_DIR/merged_CPUNET.hex"
LEGACY_APP_HEX="$BUILD_DIR/merged.hex"

if [ -f "$NEW_NET_HEX" ] && [ -f "$NEW_APP_HEX" ]; then
    NET_HEX="$NEW_NET_HEX"
    APP_HEX="$NEW_APP_HEX"
elif [ -f "$LEGACY_NET_HEX" ] && [ -f "$LEGACY_APP_HEX" ]; then
    NET_HEX="$LEGACY_NET_HEX"
    APP_HEX="$LEGACY_APP_HEX"
else
    NET_HEX="$NEW_NET_HEX"
    APP_HEX="$NEW_APP_HEX"
fi

if [ ! -f "$NET_HEX" ] || [ ! -f "$APP_HEX" ]; then
    echo "Error: Missing merged image(s)."
    echo "Expected: $NET_HEX"
    echo "Expected: $APP_HEX"
    echo "Legacy fallback: $LEGACY_NET_HEX"
    echo "Legacy fallback: $LEGACY_APP_HEX"
    echo "Rebuild with SB_CONFIG_MERGED_HEX_FILES=y."
    exit 1
fi

echo "Flashing $APP_HEX and $NET_HEX"

# Backup UICR if neither left nor right is specified
if [ -z "$LEFT" ] && [ -z "$RIGHT" ]; then
    nrfjprog --readuicr "$REPO_ROOT/tools/flash/uicr_backup.hex" -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
fi

# Flash network core (CPUNET)
nrfjprog --program "$NET_HEX" --chiperase --verify -f $CHIP --coprocessor CP_NETWORK --snr $SNR --clockspeed $CLOCKSPEED

# Flash application core (CPUAPP)
nrfjprog --program "$APP_HEX" --chiperase --verify -f $CHIP --coprocessor CP_APPLICATION --snr $SNR --clockspeed $CLOCKSPEED

# Restore UICR if neither left nor right is specified
if [ -z "$LEFT" ] && [ -z "$RIGHT" ]; then
    nrfjprog --program "$REPO_ROOT/tools/flash/uicr_backup.hex" -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED --verify
fi

# Set left/right configuration
if [ "$LEFT" == true ]; then
    nrfjprog --memwr 0x00FF80F4 --val 0 -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
elif [ "$RIGHT" == true ]; then
    nrfjprog --memwr 0x00FF80F4 --val 1 -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
fi

# Set standalone mode configuration if requested
if [ "$STANDALONE" == true ]; then
    nrfjprog --memwr 0x00FF80FC --val 0 -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
    echo "Device configured for standalone mode"
fi

# Set hardware version if provided
if [ -n "$HW_VERSION" ]; then
    nrfjprog --memwr 0x00FF8100 --val $HW_VALUE -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
    echo "Hardware version set to $HW_VERSION"
fi

# Reset the complete SoC, then issue an application soft reset. The pin reset
# gives both nRF5340 cores and peripherals a clean start. The following soft
# reset sets SREQ, which the application treats as an explicit power-on request.
echo "Resetting device..."
nrfjprog --pinreset -f $CHIP --snr $SNR --clockspeed $CLOCKSPEED
# Allow the bootloader and application to finish handling the pin reset before
# setting the SREQ reset reason used by PowerManager. Resetting during MCUboot
# can cause that reason to be consumed before the application reads it.
sleep 5
nrfjprog --reset -f $CHIP --coprocessor CP_APPLICATION --snr $SNR --clockspeed $CLOCKSPEED
echo "Device reset; application is starting."
