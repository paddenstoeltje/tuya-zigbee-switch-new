/********************************************************************
 * Zigbee2MQTT external converter for the AVATTO push-2-dim firmware
 * (custom firmware based on romasku/tuya-zigbee-switch).
 *
 * Covers three devices, each gang exposed as a normal dimmable light:
 *   - TS0001-P2D  (1 gang)
 *   - TS0002-P2D  (2 gang)
 *   - TS0004-P2D  (4 gang)
 *
 * Each light is standard On/Off (0x0006) + Level Control (0x0008).
 * The firmware also publishes manufacturer-specific timing attributes on
 * the On/Off cluster (0xff10..0xff15) which are exposed here as config
 * entities so you can tune the push2dim behaviour from the Z2M UI.
 *
 * Install: Settings -> External converters -> add this file, then restart
 * Z2M and re-interview the device.
 ********************************************************************/
const {
    light,
    deviceEndpoints,
    numeric,
    enumLookup,
} = require("zigbee-herdsman-converters/lib/modernExtend");

// --- manufacturer-specific push2dim timing attributes (On/Off cluster) ---
const p2d = {
    pulseMs: (eps) =>
        numeric({
            name: "pulse_ms",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff10, type: 0x21 }, // uint16
            description: "Length of the on/off toggle pulse sent to the driver",
            valueMin: 20,
            valueMax: 1000,
            unit: "ms",
            entityCategory: "config",
        }),
    timeBeforeDimMs: (eps) =>
        numeric({
            name: "time_before_dim_ms",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff11, type: 0x21 }, // uint16
            description:
                "How long the relay must stay closed before the driver starts ramping",
            valueMin: 200,
            valueMax: 3000,
            unit: "ms",
            entityCategory: "config",
        }),
    maxDimTimeMs: (eps) =>
        numeric({
            name: "max_dim_time_ms",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff12, type: 0x21 }, // uint16
            description: "Time for a full 0..100% brightness sweep of the driver",
            valueMin: 500,
            valueMax: 10000,
            unit: "ms",
            entityCategory: "config",
        }),
    flipPulseMs: (eps) =>
        numeric({
            name: "flip_pulse_ms",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff13, type: 0x21 }, // uint16
            description:
                "Short throwaway hold used to flip the ramp direction when needed",
            valueMin: 20,
            valueMax: 500,
            unit: "ms",
            entityCategory: "config",
        }),
    minLevel: (eps) =>
        numeric({
            name: "min_level",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff14, type: 0x20 }, // uint8
            description: "Lowest reachable brightness level (1..254)",
            valueMin: 1,
            valueMax: 254,
            entityCategory: "config",
        }),
    nextDir: (eps) =>
        enumLookup({
            name: "next_dim_direction",
            endpointNames: eps,
            cluster: "genOnOff",
            attribute: { ID: 0xff15, type: 0x30 }, // enum8
            lookup: { up: 0, down: 1 },
            description:
                "Direction the next hold will ramp (diagnostic / manual re-sync)",
            entityCategory: "config",
        }),
};

function p2dLight(model, zigbeeModel, endpoints) {
    const eps = Object.keys(endpoints);
    return {
        zigbeeModel: [zigbeeModel],
        model,
        vendor: "AVATTO-custom",
        description: "Push-2-Dim custom firmware (dimmable light per gang)",
        extend: [
            deviceEndpoints({ endpoints }),
            light({ endpointNames: eps, configureReporting: true }),
            p2d.pulseMs(eps),
            p2d.timeBeforeDimMs(eps),
            p2d.maxDimTimeMs(eps),
            p2d.flipPulseMs(eps),
            p2d.minLevel(eps),
            p2d.nextDir(eps),
        ],
    };
}

const definitions = [
    p2dLight("ZWSM16-1-P2D", "TS0001-P2D", { l1: 1 }),
    p2dLight("ZWSM16-2-P2D", "TS0002-P2D", { l1: 1, l2: 2 }),
    p2dLight("ZWSM16-4-P2D", "TS0004-P2D", { l1: 1, l2: 2, l3: 3, l4: 4 }),
];

module.exports = definitions;
