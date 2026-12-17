const elVersionBadge = document.getElementById("version_badge");
const elBtnToggle = document.getElementById("btn_toggle");
const elBtnReset = document.getElementById("btn_reset");

// Banners
const elBannerExtensionDown = document.getElementById("banner_extension_down");
const elBannerConflict = document.getElementById("banner_ping_service_conflict");
const elBannerStopped = document.getElementById("banner_stopped");
const elBannerWaiting = document.getElementById("banner_waiting");
const elBannerWaitingMsg = document.getElementById("banner_waiting_msg");
const elBannerMavError = document.getElementById("banner_mav_error");
const elBannerMavErrorMsg = document.getElementById("banner_mav_error_msg");
const elBannerHealthy = document.getElementById("banner_healthy");
const elBannerHealthyMsg = document.getElementById("banner_healthy_msg");

// Live Status cards
const elCardMode = document.getElementById("card_mode");
const elCardModeSub = document.getElementById("card_mode_sub");
const elCardDistance = document.getElementById("card_distance");
const elCardDistanceMm = document.getElementById("card_distance_mm");
const elCardConfidence = document.getElementById("card_confidence");
const elCardPingNumber = document.getElementById("card_ping_number");
const elCardPingHz = document.getElementById("card_ping_hz");
const elCardPktHz = document.getElementById("card_pkt_hz");
const elCardMavHz = document.getElementById("card_mav_hz");
const elCardMavStatus = document.getElementById("card_mav_status");
const elCardGain = document.getElementById("card_gain");
const elCardScanWindow = document.getElementById("card_scan_window");
const elCardScanMm = document.getElementById("card_scan_mm");
const elCardTxDuration = document.getElementById("card_tx_duration");

// Running Statistics cards & table
const elCardElapsed = document.getElementById("card_elapsed");
const elCardProfileCount = document.getElementById("card_profile_count");
const elCardTotalMessages = document.getElementById("card_total_messages");
const elCardTotalRate = document.getElementById("card_total_rate");
const elCardUniquePings = document.getElementById("card_unique_pings");
const elCardUniqueRate = document.getElementById("card_unique_rate");
const elCardCtrlTransitions = document.getElementById("card_ctrl_transitions");
const elCardCtrlUpdates = document.getElementById("card_ctrl_updates");
const elCardMavCounts = document.getElementById("card_mav_counts");
const elCardMavDrops = document.getElementById("card_mav_drops");
const elCardMavRtt = document.getElementById("card_mav_rtt");
const elStatsTableBody = document.getElementById("stats_table_body");

// Device & Configuration cards
const elCardDeviceInfo = document.getElementById("card_device_info");
const elCardDeviceFw = document.getElementById("card_device_fw");
const elCardSos = document.getElementById("card_sos");
const elCardVoltage = document.getElementById("card_voltage");
const elCardBridge = document.getElementById("card_bridge");
const elCardMavUrl = document.getElementById("card_mav_url");

let currentRunning = false;
let controlInFlight = false;
let pollInFlight = false;

function formatElapsed(seconds) {
    if (seconds == null || Number.isNaN(seconds)) {
        return "0.0 s";
    }
    if (seconds < 60) {
        return `${seconds.toFixed(1)} s`;
    }
    const mins = Math.floor(seconds / 60);
    const secs = Math.floor(seconds % 60);
    if (mins < 60) {
        return `${mins}m ${secs.toString().padStart(2, "0")}s`;
    }
    const hours = Math.floor(mins / 60);
    const remMins = mins % 60;
    return `${hours}h ${remMins.toString().padStart(2, "0")}m ${secs.toString().padStart(2, "0")}s`;
}

function setBannerVisible(el, visible) {
    el.className = visible ? "status-shown" : "status-hidden";
}

function renderOffline() {
    setBannerVisible(elBannerExtensionDown, true);
    setBannerVisible(elBannerConflict, false);
    setBannerVisible(elBannerStopped, false);
    setBannerVisible(elBannerWaiting, false);
    setBannerVisible(elBannerMavError, false);
    setBannerVisible(elBannerHealthy, false);
}

function renderStatus(data) {
    currentRunning = Boolean(data.running);
    elBtnToggle.textContent = currentRunning ? "Stop" : "Start";
    if (data.version) {
        elVersionBadge.textContent = data.version;
    }

    const config = data.config || {};
    const rates = data.rates || {};
    const latest = data.latest || null;
    const stats = data.stats || {};
    const ctrl = data.controller || {};
    const mav = data.mavlink || null;
    const device = data.device || {};
    const pingService = data.ping_service || {};

    // Banners
    setBannerVisible(elBannerExtensionDown, false);
    setBannerVisible(elBannerConflict, Boolean(pingService.mavlink_driver_enabled));
    setBannerVisible(elBannerStopped, !currentRunning);

    const waitingOrStalled = currentRunning && (Boolean(data.waiting_for_data) || Boolean(data.stalled));
    setBannerVisible(elBannerWaiting, waitingOrStalled);
    if (waitingOrStalled) {
        if (data.stalled) {
            elBannerWaitingMsg.textContent =
                `Ping1D stream stalled on ${config.host}:${config.port} — re-sending continuous_start(1300)...`;
        } else {
            elBannerWaitingMsg.textContent =
                `Waiting for Ping1D profile data from ${config.host}:${config.port}...`;
        }
    }

    const hasMavErrors = Boolean(mav && mav.error_count > 0);
    setBannerVisible(elBannerMavError, hasMavErrors);
    if (hasMavErrors) {
        const errSuffix = mav.last_error ? ` (last: ${mav.last_error})` : "";
        elBannerMavErrorMsg.textContent = `mavlink2rest POST errors: ${mav.error_count}${errSuffix}`;
    }

    const healthy = currentRunning && !waitingOrStalled;
    setBannerVisible(elBannerHealthy, healthy);
    if (healthy) {
        const pingHzText = rates.ping_hz != null ? rates.ping_hz.toFixed(1) : "0.0";
        elBannerHealthyMsg.textContent = `Streaming in ${data.mode} mode — ${pingHzText} Hz`;
    }

    // Live Status cards
    elCardMode.textContent = data.mode || "--";
    const targetRateText = config.rate_hz > 0 ? `${config.rate_hz} Hz` : "max Hz";
    elCardModeSub.textContent = `Config: ${config.configured_mode || "--"} @ ${targetRateText}`;

    if (latest) {
        elCardDistance.textContent = `${(latest.distance_mm / 1000.0).toFixed(2)} m`;
        elCardDistanceMm.textContent = `${latest.distance_mm} mm`;
        elCardConfidence.textContent = `${latest.confidence}%`;
        elCardPingNumber.textContent = `Ping #${latest.ping_number}`;
        elCardGain.textContent = String(latest.gain_setting);
        const scanStartM = (latest.scan_start_mm / 1000.0).toFixed(2);
        const scanEndM = ((latest.scan_start_mm + latest.scan_length_mm) / 1000.0).toFixed(2);
        elCardScanWindow.textContent = `${scanStartM} – ${scanEndM} m`;
        elCardScanMm.textContent = `[${latest.scan_start_mm}, ${latest.scan_start_mm + latest.scan_length_mm}] mm`;
        elCardTxDuration.textContent = `${latest.transmit_duration_us} us`;
    } else {
        elCardDistance.textContent = "--";
        elCardDistanceMm.textContent = "-- mm";
        elCardConfidence.textContent = "--";
        elCardPingNumber.textContent = "Ping #--";
        elCardGain.textContent = "--";
        elCardScanWindow.textContent = "--";
        elCardScanMm.textContent = "-- mm";
        elCardTxDuration.textContent = "--";
    }

    elCardPingHz.textContent = rates.ping_hz != null ? `${rates.ping_hz.toFixed(1)} Hz` : "--";
    elCardPktHz.textContent = `Packets: ${rates.packet_hz != null ? rates.packet_hz.toFixed(1) : "0.0"} Hz`;

    if (config.send_mavlink) {
        elCardMavHz.textContent = rates.mavlink_hz != null ? `${rates.mavlink_hz.toFixed(1)} Hz` : "0.0 Hz";
        elCardMavStatus.textContent = hasMavErrors ? `${mav.error_count} errors` : "Forwarding DISTANCE_SENSOR";
    } else {
        elCardMavHz.textContent = "Disabled";
        elCardMavStatus.textContent = "--no-mavlink";
    }

    // Running Statistics
    elCardElapsed.textContent = formatElapsed(data.elapsed_s);
    elCardProfileCount.textContent = `Profile packets: ${stats.profile_count ?? 0}`;
    elCardTotalMessages.textContent = String(stats.total_messages ?? 0);
    elCardTotalRate.textContent = `${(stats.total_rate_hz ?? 0).toFixed(2)} Hz avg`;
    elCardUniquePings.textContent = String(stats.unique_ping_count ?? 0);
    elCardUniqueRate.textContent = `${(stats.unique_ping_rate_hz ?? 0).toFixed(2)} Hz avg`;

    elCardCtrlTransitions.textContent =
        `AUTO->MANUAL: ${ctrl.transitions_to_manual ?? 0} | MANUAL->AUTO: ${ctrl.transitions_to_auto ?? 0}`;
    elCardCtrlUpdates.textContent =
        `Range updates: ${ctrl.range_updates ?? 0} | Gain updates: ${ctrl.gain_updates ?? 0}`;

    if (mav) {
        elCardMavCounts.textContent = `Sent: ${mav.sent_count} (${mav.avg_rate_hz.toFixed(2)} Hz)`;
        elCardMavDrops.textContent = `Dropped: ${mav.dropped_count} | Errors: ${mav.error_count}`;
        if (mav.post_rtt_mean_ms != null) {
            elCardMavRtt.textContent =
                `${mav.post_rtt_min_ms.toFixed(2)} / ${mav.post_rtt_mean_ms.toFixed(2)} / ${mav.post_rtt_max_ms.toFixed(2)} ms`;
        } else {
            elCardMavRtt.textContent = "--";
        }
    } else {
        elCardMavCounts.textContent = "Disabled";
        elCardMavDrops.textContent = "--";
        elCardMavRtt.textContent = "--";
    }

    // Per-message table
    const messages = Array.isArray(stats.messages) ? stats.messages : [];
    elStatsTableBody.replaceChildren();
    if (messages.length === 0) {
        const row = document.createElement("tr");
        const cell = document.createElement("td");
        cell.colSpan = 4;
        cell.className = "empty-row";
        cell.textContent = "No messages received yet";
        row.appendChild(cell);
        elStatsTableBody.appendChild(row);
    } else {
        for (const item of messages) {
            const row = document.createElement("tr");

            const tdId = document.createElement("td");
            tdId.textContent = String(item.id);
            row.appendChild(tdId);

            const tdName = document.createElement("td");
            tdName.textContent = String(item.name);
            row.appendChild(tdName);

            const tdCount = document.createElement("td");
            tdCount.className = "num";
            tdCount.textContent = String(item.count);
            row.appendChild(tdCount);

            const tdRate = document.createElement("td");
            tdRate.className = "num";
            tdRate.textContent = Number(item.rate_hz).toFixed(2);
            row.appendChild(tdRate);

            elStatsTableBody.appendChild(row);
        }
    }

    // Device & Configuration
    const devInfo = device.info || null;
    const genInfo = device.general_info || null;
    if (devInfo) {
        elCardDeviceInfo.textContent = `Type ${devInfo.device_type} (rev ${devInfo.device_revision})`;
        elCardDeviceFw.textContent = `Firmware: ${devInfo.firmware_version}`;
    } else {
        elCardDeviceInfo.textContent = "Unknown";
        elCardDeviceFw.textContent = "Firmware: --";
    }

    if (device.speed_of_sound_mm_s != null) {
        const sosM = (device.speed_of_sound_mm_s / 1000.0).toFixed(1);
        elCardSos.textContent = `${sosM} m/s (${device.speed_of_sound_mm_s} mm/s)`;
    } else {
        elCardSos.textContent = "Unknown";
    }
    elCardVoltage.textContent = genInfo && genInfo.voltage_5_mv != null
        ? `5V rail: ${(genInfo.voltage_5_mv / 1000.0).toFixed(2)} V`
        : "5V rail: --";

    elCardBridge.textContent = `Bridge: ${config.host || "--"}:${config.port ?? "--"}`;
    elCardMavUrl.textContent = config.send_mavlink
        ? `mavlink2rest: ${config.mavlink2rest_url || "--"}`
        : "mavlink2rest: disabled";
}

async function fetchStatus() {
    if (pollInFlight) {
        return;
    }
    pollInFlight = true;
    try {
        const response = await fetch("status");
        if (!response.ok) {
            renderOffline();
            return;
        }
        const data = await response.json();
        renderStatus(data);
    } catch (err) {
        console.error(err);
        renderOffline();
    } finally {
        pollInFlight = false;
    }
}

async function sendControl(action) {
    if (controlInFlight) {
        return;
    }
    controlInFlight = true;
    elBtnToggle.disabled = true;
    elBtnReset.disabled = true;
    try {
        const response = await fetch("control", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action }),
        });
        if (response.ok) {
            const data = await response.json();
            renderStatus(data);
        }
    } catch (err) {
        console.error(err);
        renderOffline();
    } finally {
        controlInFlight = false;
        elBtnToggle.disabled = false;
        elBtnReset.disabled = false;
    }
}

function toggleDriver() {
    sendControl(currentRunning ? "stop" : "start");
}

fetchStatus();
setInterval(fetchStatus, 500);
