#pragma once
#include "mesh/MeshModule.h"
#include "concurrency/OSThread.h"
#include <vector>

// Configuration defines
#define TRIANGULATION_ENABLED 1                // Enable/disable module
#define TRIANGULATION_UPDATE_INTERVAL 10000    // Update position every 10 seconds (ms)
#define ANCHOR_TIMEOUT_MS 300000               // 5 minutes - poll anchor if no packets
#define SNR_MAX_AGE_MS 600000                  // 10 minutes - SNR data expires
#define MIN_ANCHORS_FOR_FIX 1                  // Minimum anchors needed (1 for testing)
#define TRIANGULATION_HOP_LIMIT 1              // Traceroute hop limit

// SNR to Distance calibration: distance = a * SNR + b
#define SNR_TO_DIST_A -34.0f
#define SNR_TO_DIST_B 355.0f

/**
 * Triangulation GPS Module
 * 
 * Uses RSSI/SNR from packets received from fixed anchor nodes to calculate position
 * via weighted centroid trilateration. Replaces GPS position with calculated position.
 * 
 * Features:
 * - Collects SNR from static anchor nodes
 * - Actively polls anchors via Traceroute if no packets received
 * - Calculates position using weighted centroid algorithm
 * - Updates system position via nodeDB->setLocalPosition()
 */

// Anchor node runtime data
struct AnchorNode {
    uint32_t nodeId;          // Node ID
    double latitude;          // Known latitude
    double longitude;         // Known longitude
    int16_t altitude_msl;     // Altitude MSL in meters
    float last_snr;           // Last received SNR
    uint32_t last_heard;      // Last time we heard from this node (millis)
    bool valid;               // Is SNR data valid/recent?
};

// Static anchor node configuration (to be filled with real data)
struct AnchorNodeConfig {
    uint32_t nodeId;
    double lat;
    double lon;
    int16_t altitude_msl;
};

class TriangulationModule : public MeshModule, private concurrency::OSThread
{
  private:
    std::vector<AnchorNode> anchors;
    uint32_t last_position_update = 0;

  public:
    TriangulationModule();

    /**
     * Get anchor by node ID
     */
    AnchorNode *getAnchor(uint32_t nodeId);

    /**
     * Count valid anchors (with recent SNR data)
     */
    int countValidAnchors();

  protected:
    /**
     * Module setup - called once at initialization
     */
    virtual void setup() override;

    /**
     * Called to handle incoming packets
     */
    virtual ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;

    /**
     * Periodic work - called every TRIANGULATION_UPDATE_INTERVAL
     */
    virtual int32_t runOnce() override;

    /**
     * We want to see all packets to collect SNR data
     * Note: promiscuous mode is set in setup(), this just enables the module
     */
    virtual bool wantPacket(const meshtastic_MeshPacket *p) override { 
        return TRIANGULATION_ENABLED && !p->via_mqtt; 
    }

  private:
    /**
     * Convert SNR to distance using calibration
     */
    float snrToDistance(float snr);

    /**
     * Calculate position using weighted centroid trilateration
     * Returns true if successful
     */
    bool calculatePosition(double &lat, double &lon, int16_t &altitude);

    /**
     * Update system position via nodeDB
     */
    void updatePosition(double lat, double lon, int16_t altitude);

    /**
     * Send traceroute packet to anchor node
     */
    void sendTraceroute(uint32_t targetNodeId);
};

extern TriangulationModule *triangulationModule;
