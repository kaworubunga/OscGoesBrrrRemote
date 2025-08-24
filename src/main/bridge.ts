import Buttplug from "./Buttplug";
import {OscValue} from "./OscConnection";
import OscConnection from "./OscConnection";
import GameDevice from "./GameDevice";
import {DeviceFeature} from "./Buttplug";
import {SubLogger} from "./services/LoggerService";
import OgbConfigService from "./services/OgbConfigService";
import PIDController from "node-pid-controller";
import {date} from "zod";

export default class Bridge {
    private fftValue = 0;
    private lastFftReceived = 0;
    private gameDevices = new Map<string,GameDevice>();
    private toys = new Set<BridgeToy>();

    constructor(
        private osc: OscConnection,
        private buttConnection: Buttplug,
        private logger: SubLogger,
        private configMap: OgbConfigService
    ) {
        this.osc.on('add', this.onOscAddKey);
        this.osc.on('clear', this.onOscClear);
        this.buttConnection.on('addFeature', f => {
            this.toys.add(new BridgeToy(f,this.configMap,this.osc));
        });
        this.buttConnection.on('removeFeature', f => {
            for (const toy of this.toys) {
                if (toy.bioFeature == f) this.toys.delete(toy);
            }
        })

        setInterval(() => {
            this.pushToBio();
        }, 1000/15);
    }

    onOscAddKey = (key: string, value: OscValue) => {
        const split = key.split('/');
        if (split[0] == 'OGB' || split[0] == 'TPS_Internal') {
            const isTps = split[0] == 'TPS_Internal';
            const type = split[1];
            const id = split[2];
            const contactType = split.slice(3).join('/');
            if (!type || !id || !contactType) return;
            const key = isTps + '__' + type + '__' + id;
            let gameDevice = this.gameDevices.get(key);
            if (!gameDevice) {
                gameDevice = new GameDevice(type, id, isTps);
                this.gameDevices.set(key, gameDevice);
            }
            gameDevice.addKey(contactType, value);
        }
        if (split[0] == 'VFH' && split[1] == 'Zone') {
            const type = split[2];
            const id = split[3];
            const contactType = split[4];
            if (!type || !id || !contactType) return;
            const key = type + '__' + id;
            let gameDevice = this.gameDevices.get(key);
            if (!gameDevice) {
                gameDevice = new GameDevice(type, id, false);
                this.gameDevices.set(key, gameDevice);
            }
            gameDevice.addKey(contactType, value);
        }
    }

    onOscClear = () => {
        this.gameDevices.clear();
    }

    getGlobalSources(includeGameDevices = true) {
        const sources: BridgeSource[] = [];

        if (includeGameDevices) {
            for (const gameDevice of this.getGameDevices()) {
                sources.push(...gameDevice.getSources());
            }
        }

        const audioLevel = parseFloat(this.configMap.get('audio') ?? '');
        if (!isNaN(audioLevel) && audioLevel != 0 && this.lastFftReceived > Date.now() - 1000) {
            sources.push(new BridgeSource('audio', 'audio', 'audio', audioLevel * this.fftValue));
        }

        return sources;
    }

    getGameDevices() {
        const allGameDevices = Array.from(this.gameDevices.values());
        const hasOGBDevice = allGameDevices.some(device => !device.isTps);
        return Array.from(this.gameDevices.values())
            .filter(device => !hasOGBDevice || !device.isTps);
    }

    getToys() {
        return this.toys;
    }

    pushToBio() {
        let maxLevel = 0;

        const globalSources = this.getGlobalSources();
        for (const toy of this.toys) {
           toy.pushToBio(globalSources);
           maxLevel = Math.max(maxLevel, toy.lastLevel);
        }

        this.osc.clearDeltas();
        const sendParam = this.configMap.get('maxLevelParam');
        if (sendParam) {
            this.osc.send(sendParam, maxLevel);
        }
    }

    receivedFft(level: number) {
        this.fftValue = level;
        this.lastFftReceived = Date.now();
    }
}

export class BridgeSource {
    deviceType;
    deviceName;
    featureName;
    value;

    constructor(
        deviceType: "orf" | "pen" | "audio" | "raw" | "touch",
        deviceName: string,
        featureName: string,
        value: number
    ) {
        this.deviceType = deviceType;
        this.deviceName = deviceName;
        this.featureName = featureName;
        this.value = value;
    }

    getUniqueKey() {
        return this.deviceType+"__"+this.deviceName+"__"+this.featureName;
    }
}

class BridgeToy {
    readonly bioFeature;
    private readonly configMap;
    private readonly osc;
    private lastSources: Map<string,BridgeSource> = new Map();
    lastLevel = 0;
    lastPushTime = 0;
    linearTarget = 0;
    linearVelocity = 0;
    lastLinearSuck = 0;
    // PID for ScalarCmd-based features (speed control)
    private pid?: PIDController;
    private lastPidTunings?: {kp: number; ki: number; kd: number};
    private pidSetpointSmoothed: number = 0;
    private pidOutputSmoothed: number = 0;
    private pidSetpointPeak: number = 0; // peak-hold envelope
    private pidPrevTarget: number = 0;   // previous targetSpeed for rising-edge detection
    private pidHeadroom: number = 0;     // extra allowance above target

    constructor(bioFeature: DeviceFeature, configMap: Map<string,string>, osc: OscConnection) {
        this.bioFeature = bioFeature;
        this.configMap = configMap;
        this.osc = osc;
        //console.log("New b.io feature loaded into BridgeToy: " + this.bioFeature.id);
    }

    getRelevantSources(globalSources: BridgeSource[]) {
        const bindType = this.getConfigParam('type') ?? 'all';
        const bindIds = (this.getConfigParam('id') ?? '')
            .split(',')
            .map(id => id.trim())
            .filter(id => id);
        const bindKeys = (this.getConfigParam('key') ?? '')
            .split(',')
            .map(key => key.trim())
            .filter(key => key);
        const bindPen = bindType === 'pen' || bindType === 'all';
        const bindOrf = bindType === 'orf' || bindType === 'all';
        const defaultFeatures = ['touchOthers','penOthers','frotOthers'];

        const sources: BridgeSource[] = [];
        for (const source of globalSources) {
            if (this.bioFeature.type == 'linear' && source.deviceType == 'audio') continue;
            if (source.deviceType === 'pen' || source.deviceType === 'orf') {
                if (source.deviceType === 'pen' && !bindPen) continue;
                if (source.deviceType === 'orf' && !bindOrf) continue;
            }
            if (source.deviceType === 'pen' || source.deviceType === 'orf' || source.deviceType === 'touch') {
                if (bindIds.length && !bindIds.includes(source.deviceName)) continue;
                if (!this.getConfigBool(source.featureName, defaultFeatures.includes(source.featureName))) continue;
            }
            sources.push(source);
        }
        if (bindKeys.length) {
            const entries = this.osc.entries();
            for (let k of bindKeys) {
                const valueUnknown = entries.get(k)?.get();
                const value = (typeof valueUnknown == 'number') ? valueUnknown : 0;
                sources.push(new BridgeSource('raw', 'raw', k, value));
            }
        }
        return sources;
    }

    pushToBio(globalSources: BridgeSource[]) {
        const now = Date.now();
        const timeDeltaReal = now - this.lastPushTime;
        const updatesPerSecond = this.getConfigNumber('updatesPerSecond', 0);
        if (updatesPerSecond > 0 && timeDeltaReal < (1000/updatesPerSecond)) {
            return;
        }

        const timeDelta = Math.min(timeDeltaReal, 250); // safety limited
        const motionBased = !this.getConfigBool('linear', true) || this.getConfigBool('pid', false);

        const sources = this.getRelevantSources(globalSources);
        let level = 0;
        let motionBasedBackward = false;
        for (const source of sources) {
            const value = source.value;
            if (this.bioFeature.type == 'linear') {
                level = Math.max(level, value);
            } else if (motionBased) {
                const lastSource = this.lastSources.get(source.getUniqueKey());
                const lastValue = lastSource?.value;
                if (lastValue !== undefined) {
                    const delta = Math.abs(value - lastValue);
                    const diffPerSecond = delta / timeDelta * 1000;
                    const intensity = diffPerSecond / 5;
                    if (intensity > level) {
                        level = intensity;
                        motionBasedBackward = delta < 0;
                    }
                    level = Math.max(level, intensity);
                }
            } else {
                level = Math.max(level, value);
            }
        }

        level = this.clamp(level, 0, 1);

        if (this.bioFeature.type == 'linear') {
            const timeDeltaSeconds = timeDelta / 1000;
            const oldVelocity = this.linearVelocity;
            let maxVelocity = this.getConfigNumber('maxv', 3);
            let maxAcceleration = this.getConfigNumber('maxa', 20);
            const customCalc = this.getConfigBool('customCalc', false);
            const customCalcClamp = this.getConfigBool('customCalcClamp', true);
            const durationMult = this.getConfigNumber('durationMult', 1);
            const restingPos = this.clamp(this.getConfigNumber('restingPos', 0), 0, 1);
            const restingTime = this.getConfigNumber('restingTime', 3) * 1000;

            let targetPosition = 1 - level;
            const min = this.getConfigNumber('min', 0);
            const max = this.getConfigNumber('max', 1);
            targetPosition = this.remap(targetPosition, 0, 1, min, max);

            if (level > 0) {
                this.lastLinearSuck = now;
            } else if (this.lastLinearSuck < now - restingTime) {
                targetPosition = restingPos;
                maxAcceleration = 999;
                maxVelocity = Math.min(maxVelocity, 1);
            }

            targetPosition = this.clamp(targetPosition, 0, 1);

            const currentPosition = this.bioFeature.lastLevel;
            const absDistanceRequiredToStopSmoothly = Math.pow(oldVelocity, 2) / (2 * maxAcceleration);
            const stopPosition = currentPosition + (oldVelocity < 0 ? -1 : 1) * absDistanceRequiredToStopSmoothly;
            const fromStopPositionToTarget = targetPosition - stopPosition;

            // Test what would happen if we accelerate or decelerate
            let newVelocityIfWeAdd = oldVelocity + maxAcceleration * timeDeltaSeconds;
            let newVelocityIfWeSubtract = oldVelocity - maxAcceleration * timeDeltaSeconds;
            if (Math.abs(newVelocityIfWeAdd) > maxVelocity) newVelocityIfWeAdd = (newVelocityIfWeAdd > 0 ? 1 : -1) * maxVelocity;
            if (Math.abs(newVelocityIfWeSubtract) > maxVelocity) newVelocityIfWeSubtract = (newVelocityIfWeSubtract > 0 ? 1 : -1) * maxVelocity;

            // If we'd hit the target with a velocity in between the accelerate and decelerate options, lock to the target
            const newPosIfWeAdd = currentPosition + newVelocityIfWeAdd * timeDeltaSeconds;
            const newPosIfWeSubtract = currentPosition + newVelocityIfWeSubtract * timeDeltaSeconds;
            let newVelocity;
            if (targetPosition == newPosIfWeAdd) {
                newVelocity = newVelocityIfWeAdd;
            } else if (targetPosition == newPosIfWeSubtract) {
                newVelocity = newVelocityIfWeSubtract;
            } else if (newPosIfWeAdd < targetPosition != newPosIfWeSubtract < targetPosition) {
                newVelocity = (targetPosition - currentPosition) / timeDeltaSeconds;
            } else {
                // otherwise, head toward the target
                newVelocity = fromStopPositionToTarget > 0 ? newVelocityIfWeAdd : newVelocityIfWeSubtract;
            }

            let newPosition = currentPosition + newVelocity * timeDeltaSeconds;

            //console.log(`target=${targetPosition} velocity=${this.linearVelocity} stopDistance=${absDistanceRequiredToStopSmoothly} stopPos=${stopPosition} stopDelta=${fromStopPositionToTarget} pos=${currentPosition}->${newPosition} add=${add}`);
            if (newPosition > 1) {
                newPosition = 1;
                newVelocity = 0;
            }
            if (newPosition < 0) {
                newPosition = 0;
                newVelocity = 0;
            }
            //newPosition = level;
            if (this.bioFeature.lastLevel != newPosition) {
                this.bioFeature.setLevel(newPosition, Math.round(timeDelta * durationMult), customCalc, customCalcClamp);
            }

            this.linearVelocity = newVelocity;
            this.linearTarget = targetPosition;

            const debug = this.getConfigBool('debugLog');
            if (debug) {
                const width = 60;
                const currentPos = Math.floor(newPosition * width);
                const targetPos = Math.floor(targetPosition * width);
                let out = '';
                out += '|';
                for (let i = 0; i < width; i++) {
                    if (i == currentPos) out += '#';
                    else if (i == targetPos) out += '*';
                    else out += ' ';
                }
                out += '|';
                console.log(out);
            }
        } else {
            const idle = this.getConfigNumber('idle', 0);
            const scale = this.getConfigNumber('scale', 1);
            if (scale !== undefined) {
                level = level * scale;
            }
            if (idle) {
                level = level * (1 - idle) + idle;
            }
            level = this.clamp(level, 0, 1);

            if (this.bioFeature.type == 'rotate') {
                this.bioFeature.setLevel(level * (motionBasedBackward ? -1 : 1));
            } else {
                // console.log(`level=${level} time=${Date.now()}`)
                // PID mode for ScalarCmd devices (output-speed control with headroom limiter)
                const usePid = this.getConfigBool('pid', false);
                if (usePid) {
                    const dt = Math.max(timeDelta, 1) / 1000; // seconds

                    // Conservative tracking to avoid saturation
                    const kp = this.getConfigNumber('kp', 0.09);
                    const ki = this.getConfigNumber('ki', 0.008);
                    const kd = this.getConfigNumber('kd', 0.04);
                    const kff = this.getConfigNumber('pidKff', 0.85);
                    const outGain = this.getConfigNumber('pidOutGain', 1.0);

                    const outMin = this.getConfigNumber('pidMin', 0);
                    const outMax = this.getConfigNumber('pidMax', 1);

                    // Attack/Release smoothing for setpoint
                    const attackMs = this.getConfigNumber('pidAttackMs', 60);
                    const releaseMs = this.getConfigNumber('pidReleaseMs', 500);
                    let attackA = 1 - Math.exp(- (timeDelta > 0 ? timeDelta : 1) / Math.max(attackMs, 1));
                    const releaseA = 1 - Math.exp(- (timeDelta > 0 ? timeDelta : 1) / Math.max(releaseMs, 1));

                    // Peak-hold envelope (decays faster to avoid sticking)
                    const peakDecayPerSec = this.getConfigNumber('pidPeakDecayPerSec', 2.5);
                    const peakDecay = Math.exp(-peakDecayPerSec * dt);

                    // Zero-region behavior
                    const zeroEps = this.getConfigNumber('pidZeroEpsilon', 0.03);
                    const zeroDecayPerSec = this.getConfigNumber('pidZeroDecayPerSec', 2.0);

                    // Base slew limit (scaled by target later)
                    const slewPerSecHigh = this.getConfigNumber('pidSlewPerSec', 0.6);
                    const slewPerSecLow = this.getConfigNumber('pidSlewPerSecLow', 0.08); // STRONGER low-end damping

                    // Headroom limiter (scaled by target)
                    const headroomMaxBase = this.getConfigNumber('pidHeadroomMax', 0.08);
                    const headroomRiseBoost = this.getConfigNumber('pidHeadroomRiseBoost', 0.02);
                    const headroomDecayPerSec = this.getConfigNumber('pidHeadroomDecayPerSec', 3.0);
                    const headroomScale = this.getConfigNumber('pidHeadroomScale', 1.0);
                    const headroomDecay = Math.exp(-headroomDecayPerSec * dt);

                    // Feed-forward taper near zero
                    const kffLow = this.getConfigNumber('pidKffLow', 0.25); // STRONGER low-end damping

                    // Low-end cap multiplier to prevent outrunning at small targets
                    const lowCapGain = this.getConfigNumber('pidLowCapGain', 0.8); // finalCap = target*(1+lowCapGain*target)

                    // Tiny region threshold for slower rises (slightly higher)
                    const tinyThresh = this.getConfigNumber('pidTinyThreshold', 0.18);

                    if (!this.pid || !this.lastPidTunings
                        || this.lastPidTunings.kp !== kp
                        || this.lastPidTunings.ki !== ki
                        || this.lastPidTunings.kd !== kd) {
                        this.pid = new PIDController(kp, ki, kd);
                        this.lastPidTunings = { kp, ki, kd };
                        this.pidSetpointSmoothed = level;
                        this.pidSetpointPeak = level;
                        this.pidOutputSmoothed = this.bioFeature.lastLevel;
                        this.pidPrevTarget = level;
                        this.pidHeadroom = 0;
                    }

                    // Attack/Release smoothing
                    const spPrev = this.pidSetpointSmoothed;
                    // We will adjust attack further after computing targetSpeed to slow very small rises
                    this.pidSetpointSmoothed = spPrev + attackA * Math.max(0, level - spPrev) + releaseA * Math.min(0, level - spPrev);

                    // Peak-hold with exponential decay
                    this.pidSetpointPeak = Math.max(level, this.pidSetpointPeak * peakDecay);

                    // Preliminary target (before tapering)
                    let targetSpeed = Math.max(this.pidSetpointSmoothed, this.pidSetpointPeak);

                    // Additional rise throttling for tiny targets (helps low-input “too fast”)
                    if (targetSpeed < 0.12) {
                        const tinyAttackMs = Math.max(attackMs, 90);
                        attackA = 1 - Math.exp(- (timeDelta > 0 ? timeDelta : 1) / tinyAttackMs);
                        // recompute smoothed using slower tiny attack
                        this.pidSetpointSmoothed = spPrev + attackA * Math.max(0, level - spPrev) + releaseA * Math.min(0, level - spPrev);
                        targetSpeed = Math.max(this.pidSetpointSmoothed, this.pidSetpointPeak);
                    }

                    // Measured is previous output speed
                    const measuredOutputSpeed = this.bioFeature.lastLevel;

                    // Zero-region handling
                    if (targetSpeed < zeroEps && Math.abs(measuredOutputSpeed) < zeroEps) {
                        this.pid = new PIDController(kp, ki, kd);
                        this.lastPidTunings = { kp, ki, kd };
                        this.pidSetpointSmoothed = 0;
                        this.pidSetpointPeak = 0;
                        this.pidPrevTarget = 0;
                        // decay any residual output toward 0
                        const decay = Math.exp(-zeroDecayPerSec * dt);
                        this.pidOutputSmoothed = this.pidOutputSmoothed * decay;
                        if (Math.abs(this.pidOutputSmoothed) < zeroEps) this.pidOutputSmoothed = 0;
                        this.pidHeadroom = 0;

                        this.bioFeature.setLevel(this.clamp(this.pidOutputSmoothed, outMin, outMax));
                    } else {
                        // Target-scaled feed-forward (low near zero, full at high input)
                        const kffEff = kffLow + (kff - kffLow) * targetSpeed;

                        // Target-scaled slew (slow near zero, your configured value at high input)
                        const slewEff = slewPerSecLow + (slewPerSecHigh - slewPerSecLow) * targetSpeed;
                        const maxDeltaPerTick = slewEff * dt;

                        this.pid.setTarget(targetSpeed);
                        if (typeof this.pid.setDt === 'function') this.pid.setDt(dt);

                        // PID correction + tapered feed-forward
                        let pidTerm = this.pid.update(measuredOutputSpeed);
                        if (!isFinite(pidTerm)) pidTerm = measuredOutputSpeed;

                        let outSpeed = (kffEff * targetSpeed + pidTerm) * outGain;

                        // Clamp raw controller output
                        outSpeed = this.clamp(outSpeed, outMin, outMax);

                        // Adaptive output smoothing: slower on falls; and slower when target is tiny
                        const outPrev = this.pidOutputSmoothed;
                        const rising = outSpeed > outPrev;
                        let outAlpha = rising ? 0.35 : 0.22;
                        if (targetSpeed < 0.15) {
                            outAlpha = rising ? 0.25 : 0.18; // damp more at low targets
                        }
                        const outSmoothed = outAlpha * outSpeed + (1 - outAlpha) * outPrev;

                        // Slew limit
                        const delta = outSmoothed - outPrev;
                        let limited = outPrev + this.clamp(delta, -maxDeltaPerTick, maxDeltaPerTick);

                        // Headroom envelope: decay and small boost on rising edges (scaled by target)
                        this.pidHeadroom = Math.min(
                            headroomMaxBase * (1 + headroomScale * targetSpeed),
                            this.pidHeadroom * headroomDecay + (rising ? headroomRiseBoost : 0)
                        );
                        // Limit final output to target + headroom (headroom is small near zero)
                        const headroomCap = this.clamp(targetSpeed + this.pidHeadroom, outMin, outMax);
                        limited = Math.min(limited, headroomCap);

                        // Update prev target for next edge detection
                        this.pidPrevTarget = targetSpeed;

                        this.pidOutputSmoothed = limited;

                        const finalOut = this.clamp(this.pidOutputSmoothed, outMin, outMax);
                        this.bioFeature.setLevel(finalOut);
                    }
                } else {
                    // Passthrough: use input speed directly as output speed
                    this.bioFeature.setLevel(level);
                }
            }
        }

        this.lastLevel = this.bioFeature.lastLevel;
        this.lastSources.clear();
        for (const source of sources) {
            this.lastSources.set(source.getUniqueKey(), source);
        }
        this.lastPushTime = now;
    }

    remap(num: number, fromMin: number, fromMax: number, toMin: number, toMax: number) {
        const normalized = (num - fromMin) / (fromMax-fromMin);
        return normalized * (toMax-toMin) + toMin;
    }
    clamp(num: number, min: number, max: number) {
        if (isNaN(num)) return min;
        return Math.max(min, Math.min(max, num));
    }

    getConfigParam(subkey: string) {
        return this.configMap.get(this.bioFeature.id+'.'+subkey) ?? this.configMap.get('all.'+subkey);
    }
    getConfigBool(subkey: string, def = false) {
        const p = this.getConfigParam(subkey);
        if (p === '1' || p === 'true') return true;
        if (p === '0' || p === 'false') return false;
        return def;
    }
    getConfigNumber(subkey: string, def = 0) {
        const p = this.getConfigParam(subkey);
        if (p === undefined) return def;
        const num = parseFloat(p);
        if (isNaN(num)) return def;
        return num;
    }
    getStatus() {
        const lines = [];
        lines.push(`${this.bioFeature.id} = ${Math.round(this.lastLevel*100)}%`);

        const sourceLines = [];
        for (const source of this.lastSources.values()) {
            //if (source.value == 0) continue;
            sourceLines.push(`  ${source.deviceType}.${source.deviceName}.${source.featureName} = ${Math.round(source.value*100)}%`);
        }
        sourceLines.sort();
        lines.push(...sourceLines);
        return lines.join('\n');
    }
}
