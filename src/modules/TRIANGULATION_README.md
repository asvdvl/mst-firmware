# Triangulation Module

GPS-less positioning using RSSI/SNR trilateration from fixed anchor nodes.

## Features

- 📡 **Collects SNR** from static anchor nodes
- 📍 **Calculates position** using weighted centroid algorithm
- 🔄 **Active polling** via Traceroute if anchor nodes timeout
- 🛰️ **Replaces GPS** position with calculated coordinates
- 🔒 **Private coordinates** - anchor config not committed to git

## Setup Instructions

### 1. Configure Anchor Nodes

```bash
cd src/modules/
cp TriangulationAnchors.h.example TriangulationAnchors.h
nano TriangulationAnchors.h
```

Edit `TriangulationAnchors.h` with your real anchor node IDs and coordinates:

```cpp
static const AnchorNodeConfig ANCHOR_NODES[] = {
    {0x12345678, 51.721189, 36.119032, 150},  // Your anchor 1
    {0x23456789, 51.722797, 36.118979, 145},  // Your anchor 2
    {0x34567890, 51.726572, 36.121652, 160},  // Your anchor 3
};
```

**How to get Node IDs:**
- Meshtastic app → Node list → Long press → "Copy node ID"
- Or CLI: `meshtastic --info`

### 2. Configure Module Parameters

Edit `TriangulationModule.h` if needed:

```cpp
#define TRIANGULATION_ENABLED 1                // Enable/disable
#define TRIANGULATION_UPDATE_INTERVAL 10000    // Position update interval (ms)
#define ANCHOR_TIMEOUT_MS 300000               // 5 min - poll anchor if no packets
#define SNR_MAX_AGE_MS 600000                  // 10 min - SNR data expires
#define MIN_ANCHORS_FOR_FIX 1                  // Min anchors (1 for testing)
#define TRIANGULATION_HOP_LIMIT 1              // Traceroute hop limit

// SNR → Distance calibration
#define SNR_TO_DIST_A -34.0f                   // distance = a * SNR + b
#define SNR_TO_DIST_B 355.0f
```

### 3. Compile and Flash

Using VSCode PlatformIO:
1. Select your device (e.g., `heltec-v4`)
2. Build (Ctrl+Alt+B)
3. Upload (Ctrl+Alt+U)

### 4. Verify Operation

Connect serial monitor (115200 baud) and look for:

```
[INFO] Triangulation module initializing with 3 anchor nodes
[INFO]   Anchor 0x12345678 at 51.721189, 36.119032, 150m
[INFO] Triangulation module initialized (promiscuous mode enabled)
[DEBUG] Triangulation: Got SNR 5.2 dB from anchor 0x12345678
[INFO] Triangulation: Position 51.723456, 36.120123 (3 'satellites')
```

## How It Works

### 1. SNR Collection
- Module operates in **promiscuous mode** (sees all packets)
- Extracts `rx_snr` from packets sent by anchor nodes
- Stores SNR with timestamp for each anchor

### 2. Active Polling
- If no packet from anchor for 5 minutes → sends Traceroute with hop_limit=1
- Traceroute provides bidirectional SNR data

### 3. Position Calculation

**Algorithm:** Weighted Centroid

- **1 anchor:** Uses anchor position directly (low accuracy)
- **2 anchors:** Midpoint between them
- **3+ anchors:** Weighted average based on SNR quality

Weight formula: `weight = exp((SNR - max_SNR) / 5.0)`

Better SNR = higher weight = more influence on calculated position

### 4. Position Update
- Calls `nodeDB->setLocalPosition()` every 10 seconds
- Sets `location_source = LOC_MANUAL` (not GPS)
- Shows valid anchor count as "satellites in view"

## Configuration Tips

### SNR → Distance Calibration

Current formula: `distance = -34 * SNR + 355`

To calibrate for your environment:
1. Walk around with known GPS positions
2. Collect SNR values from anchor nodes
3. Use provided Python scripts to calculate optimal `a` and `b` parameters
4. Update `SNR_TO_DIST_A` and `SNR_TO_DIST_B`

### Anchor Placement

- **Minimum:** 3 anchors for 2D positioning
- **Recommended:** 4-6 anchors for better accuracy
- **Spacing:** Spread around coverage area (not in a line!)
- **Height:** Note altitude MSL for each anchor

### Testing with Limited Anchors

Set `MIN_ANCHORS_FOR_FIX = 1` to test with single anchor.

- 1 anchor: Position = anchor position (rough estimate)
- 2 anchors: Position = midpoint (better estimate)
- 3+ anchors: Full trilateration (best accuracy)

## Troubleshooting

### Module not initializing
- Check `TRIANGULATION_ENABLED = 1`
- Verify `TriangulationAnchors.h` exists
- Check compile errors

### No SNR data collected
```
[DEBUG] Triangulation: Got SNR X.X dB from anchor 0xXXXXXXXX
```
- If not seeing this → anchor nodes not transmitting
- Check anchor node IDs are correct
- Verify anchors are powered on and in range

### Position not updating
```
[INFO] Triangulation: Position X.XXXXXX, Y.YYYYYY
```
- If not seeing this → not enough valid anchors
- Check `MIN_ANCHORS_FOR_FIX` setting
- Verify SNR data not expired (< 10 minutes old)

### Accuracy issues
- Calibrate SNR → distance formula for your environment
- Add more anchor nodes
- Ensure anchors well-distributed (not clustered)
- Check anchor coordinate accuracy

## Files

- `TriangulationModule.h` - Module header
- `TriangulationModule.cpp` - Module implementation
- `TriangulationAnchors.h` - **Private config** (gitignored)
- `TriangulationAnchors.h.example` - Template
- `TRIANGULATION_README.md` - This file

## Future Improvements

- [ ] Admin commands to add/remove anchors dynamically
- [ ] Encrypted channel for anchor communication
- [ ] Iterative least squares (higher accuracy)
- [ ] Kalman filter for position smoothing
- [ ] 3D positioning with altitude
- [ ] Auto-calibration of SNR → distance model
- [ ] Position accuracy estimate (HDOP/PDOP)

## Credits

Based on RSSI trilateration research and weighted centroid algorithms.

Developed for Meshtastic firmware.
