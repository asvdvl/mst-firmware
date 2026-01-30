#include "TriangulationModule.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "RTC.h"
#include "Router.h"
#include <math.h>

TriangulationModule *triangulationModule;

// Include anchor nodes configuration from separate file
// Copy TriangulationAnchors.h.example to TriangulationAnchors.h and fill with your data
#include "TriangulationAnchors.h"

TriangulationModule::TriangulationModule()
    : MeshModule("Triangulation"), concurrency::OSThread("Triangulation")
{
    LOG_INFO("=== TRIANGULATION MODULE CONSTRUCTOR START ===");
    
    if (!TRIANGULATION_ENABLED) {
        LOG_INFO("Triangulation module DISABLED");
        disable();
        return;
    }

    LOG_INFO("Triangulation module initializing with %d anchor nodes", NUM_ANCHORS);

    // Initialize anchor nodes from static config
    anchors.clear();
    for (size_t i = 0; i < NUM_ANCHORS; i++) {
        AnchorNode anchor;
        anchor.nodeId = ANCHOR_NODES[i].nodeId;
        anchor.latitude = ANCHOR_NODES[i].lat;
        anchor.longitude = ANCHOR_NODES[i].lon;
        anchor.altitude_msl = ANCHOR_NODES[i].altitude_msl;
        anchor.last_snr = 0.0f;
        anchor.last_heard = 0;
        anchor.valid = false;
        anchors.push_back(anchor);

        LOG_INFO("  Anchor 0x%08x at %.6f, %.6f, %dm", 
                 anchor.nodeId, anchor.latitude, anchor.longitude, anchor.altitude_msl);
    }

    // Enable promiscuous mode to see all packets
    isPromiscuous = true;

    LOG_INFO("Triangulation module initialized (promiscuous mode enabled)");
    LOG_INFO("=== TRIANGULATION MODULE CONSTRUCTOR END ===");
}

void TriangulationModule::setup()
{
    // Empty - all initialization done in constructor like other modules
}

ProcessMessage TriangulationModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (!TRIANGULATION_ENABLED)
        return ProcessMessage::CONTINUE;

    // Skip packets with zero NodeID (locally generated) or zero SNR
    if (mp.from == 0 || mp.rx_snr == 0.0f) {
        return ProcessMessage::CONTINUE;
    }

    // Debug: count packets
    static uint32_t packet_count = 0;
    packet_count++;
    
    // Log every 10th packet to avoid spam, but log all anchor packets
    bool is_anchor = false;
    
    // Check if this packet is from an anchor node
    for (size_t i = 0; i < anchors.size(); i++) {
        if (mp.from == anchors[i].nodeId) {
            is_anchor = true;
            
            // Update SNR data
            anchors[i].last_snr = mp.rx_snr;
            anchors[i].last_heard = millis();
            anchors[i].valid = true;

            LOG_INFO("Triangulation: *** ANCHOR FOUND *** Got SNR %.1f dB from anchor 0x%08x", 
                     mp.rx_snr, anchors[i].nodeId);
            break;
        }
    }
    
    // Log non-anchor packets occasionally for debugging
    if (!is_anchor && (packet_count % 10 == 0)) {
        LOG_DEBUG("Triangulation: Packet #%d from 0x%08x (not anchor), SNR=%.1f", 
                 packet_count, mp.from, mp.rx_snr);
    }

    // Always let other modules process the packet
    return ProcessMessage::CONTINUE;
}

int32_t TriangulationModule::runOnce()
{
    if (!TRIANGULATION_ENABLED)
        return INT32_MAX;

    uint32_t now = millis();
    static uint32_t last_poll_check = 0;
    bool need_poll_log = (now - last_poll_check) > 30000; // Log poll info every 30 sec

    // Step 1: Check anchor timeouts and poll if needed
    for (size_t i = 0; i < anchors.size(); i++) {
        // If we've NEVER heard from anchor and enough time has passed, try polling
        if (anchors[i].last_heard == 0 && now > 60000) { // Wait 60 sec after boot
            LOG_WARN("Triangulation: Anchor 0x%08x NEVER heard - sending initial traceroute", 
                    anchors[i].nodeId);
            sendTraceroute(anchors[i].nodeId);
            anchors[i].last_heard = now; // Mark as attempted
            continue;
        }
        
        // If we haven't heard from anchor in ANCHOR_TIMEOUT_MS, send traceroute
        if (anchors[i].last_heard > 0 && (now - anchors[i].last_heard > ANCHOR_TIMEOUT_MS)) {
            LOG_WARN("Triangulation: 🔍 POLLING anchor 0x%08x (timeout: %d sec)", 
                    anchors[i].nodeId, (now - anchors[i].last_heard) / 1000);
            sendTraceroute(anchors[i].nodeId);
        }

        // Mark SNR data as invalid if too old
        if (anchors[i].last_heard > 0 && (now - anchors[i].last_heard > SNR_MAX_AGE_MS)) {
            if (anchors[i].valid) {
                LOG_WARN("Triangulation: ⏰ SNR from anchor 0x%08x EXPIRED (age: %d sec)", 
                        anchors[i].nodeId, (now - anchors[i].last_heard) / 1000);
                anchors[i].valid = false;
            }
        }
        
        // Periodic status log
        if (need_poll_log && anchors[i].valid) {
            LOG_INFO("Triangulation: Anchor 0x%08x: SNR=%.1f dB, age=%d sec", 
                    anchors[i].nodeId, anchors[i].last_snr, (now - anchors[i].last_heard) / 1000);
        }
    }
    
    if (need_poll_log) {
        last_poll_check = now;
    }

    // Step 2: Calculate and update position
    double lat, lon;
    int16_t altitude;
    if (calculatePosition(lat, lon, altitude)) {
        updatePosition(lat, lon, altitude);
    }

    return TRIANGULATION_UPDATE_INTERVAL;
}

AnchorNode *TriangulationModule::getAnchor(uint32_t nodeId)
{
    for (size_t i = 0; i < anchors.size(); i++) {
        if (anchors[i].nodeId == nodeId) {
            return &anchors[i];
        }
    }
    return nullptr;
}

int TriangulationModule::countValidAnchors()
{
    int count = 0;
    for (size_t i = 0; i < anchors.size(); i++) {
        if (anchors[i].valid) {
            count++;
        }
    }
    return count;
}

float TriangulationModule::snrToDistance(float snr)
{
    float distance = SNR_TO_DIST_A * snr + SNR_TO_DIST_B;
    return fmax(10.0f, distance);  // Minimum 10 meters
}

bool TriangulationModule::calculatePosition(double &est_lat, double &est_lon, int16_t &est_altitude)
{
    // Collect valid anchors
    std::vector<AnchorNode*> valid_anchors;
    for (size_t i = 0; i < anchors.size(); i++) {
        if (anchors[i].valid) {
            valid_anchors.push_back(&anchors[i]);
        }
    }

    int valid_count = valid_anchors.size();

    if (valid_count < MIN_ANCHORS_FOR_FIX) {
        LOG_WARN("Triangulation: Only %d valid anchors, need %d", valid_count, MIN_ANCHORS_FOR_FIX);
        return false;
    }

    LOG_DEBUG("Triangulation: Calculating position from %d anchors", valid_count);

    // Case 1: Single anchor - use its position
    if (valid_count == 1) {
        est_lat = valid_anchors[0]->latitude;
        est_lon = valid_anchors[0]->longitude;
        est_altitude = valid_anchors[0]->altitude_msl;
        LOG_INFO("Triangulation: Using single anchor 0x%08x position (SNR: %.1f dB)", 
                valid_anchors[0]->nodeId, valid_anchors[0]->last_snr);
        return true;
    }

    // Case 2: Two anchors - use midpoint
    if (valid_count == 2) {
        est_lat = (valid_anchors[0]->latitude + valid_anchors[1]->latitude) / 2.0;
        est_lon = (valid_anchors[0]->longitude + valid_anchors[1]->longitude) / 2.0;
        est_altitude = (valid_anchors[0]->altitude_msl + valid_anchors[1]->altitude_msl) / 2;
        LOG_INFO("Triangulation: Using midpoint between 2 anchors");
        return true;
    }

    // Case 3: Three or more anchors - weighted centroid
    // Calculate weights based on SNR: weight = exp((SNR - max_SNR) / 5.0)
    float max_snr = -1000.0f;
    for (auto a : valid_anchors) {
        if (a->last_snr > max_snr) {
            max_snr = a->last_snr;
        }
    }

    double weighted_lat = 0.0;
    double weighted_lon = 0.0;
    double weighted_alt = 0.0;
    double total_weight = 0.0;

    for (auto a : valid_anchors) {
        double weight = exp((a->last_snr - max_snr) / 5.0);
        weighted_lat += a->latitude * weight;
        weighted_lon += a->longitude * weight;
        weighted_alt += a->altitude_msl * weight;
        total_weight += weight;

        LOG_DEBUG("  Anchor 0x%08x: SNR=%.1f dB, weight=%.3f", 
                 a->nodeId, a->last_snr, weight);
    }

    est_lat = weighted_lat / total_weight;
    est_lon = weighted_lon / total_weight;
    est_altitude = (int16_t)(weighted_alt / total_weight);

    LOG_INFO("Triangulation: Position %.6f, %.6f, %dm from %d anchors",
            est_lat, est_lon, est_altitude, valid_count);

    return true;
}

void TriangulationModule::updatePosition(double lat, double lon, int16_t altitude)
{
    meshtastic_Position pos = meshtastic_Position_init_default;

    pos.latitude_i = (int32_t)(lat * 1e7);
    pos.longitude_i = (int32_t)(lon * 1e7);
    pos.altitude = altitude;
    pos.time = getValidTime(RTCQualityNTP);
    pos.location_source = meshtastic_Position_LocSource_LOC_MANUAL;  // Not GPS
    pos.PDOP = 0;
    pos.ground_speed = 0;
    pos.ground_track = 0;
    pos.sats_in_view = countValidAnchors();  // Show anchor count as "satellites"

    // Update position in NodeDB
    nodeDB->setLocalPosition(pos);

    LOG_INFO("Triangulation: Updated position to %.6f, %.6f (%d 'satellites')", 
            lat, lon, pos.sats_in_view);
}

void TriangulationModule::sendTraceroute(uint32_t targetNodeId)
{
    LOG_INFO("Triangulation: 📡 SENDING TRACEROUTE to anchor 0x%08x (hop_limit=%d)", 
             targetNodeId, TRIANGULATION_HOP_LIMIT);
    
    // Allocate a mesh packet from router
    meshtastic_MeshPacket *p = router->allocForSending();
    if (!p) {
        LOG_ERROR("Triangulation: ❌ Failed to allocate packet for traceroute");
        return;
    }

    p->to = targetNodeId;
    p->decoded.portnum = meshtastic_PortNum_TRACEROUTE_APP;
    p->decoded.want_response = true;  // Request response
    p->hop_limit = TRIANGULATION_HOP_LIMIT;  // Limit to 1 hop
    p->want_ack = false;

    // CRITICAL: Set payload size to 0 FIRST to avoid garbage
    p->decoded.payload.size = 0;
    
    // Try encoding RouteDiscovery payload
    meshtastic_RouteDiscovery route = meshtastic_RouteDiscovery_init_zero;
    
    size_t encoded_size = pb_encode_to_bytes(
        p->decoded.payload.bytes,
        sizeof(p->decoded.payload.bytes),
        meshtastic_RouteDiscovery_fields,  // Try using fields instead of _msg
        &route
    );

    if (encoded_size > 0) {
        p->decoded.payload.size = encoded_size;
        LOG_DEBUG("Triangulation: Encoded payload size: %d bytes", encoded_size);
    } else {
        LOG_WARN("Triangulation: Failed to encode, using empty payload (size=0)");
        // Payload size already set to 0 above
    }

    size_t final_size = p->decoded.payload.size;  // Save before sendToMesh
    service->sendToMesh(p, RX_SRC_LOCAL, true);
    LOG_INFO("Triangulation: ✅ Traceroute sent to 0x%08x (payload: %d bytes)", 
             targetNodeId, final_size);
}
