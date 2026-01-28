import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { Water } from 'three/addons/objects/Water.js';
import { Sky } from 'three/addons/objects/Sky.js';

// =============================================================================
// CONFIGURATION & CONSTANTS
// =============================================================================

const CONFIG = {
    // Vessel dimensions (meters)
    vessel: {
        length: 80,
        width: 18,
        height: 8,
        draft: 4,
        displacement: 5000, // tons
    },
    // Crane dimensions
    crane: {
        baseHeight: 3,
        mainBoomLength: 20,
        knuckleBoomLength: 12,
        baseRadius: 1.5,
    },
    // Physics
    physics: {
        gravity: 9.81,
        waterDensity: 1025, // kg/m³
        payloadMass: 5000, // kg
    }
};

// =============================================================================
// JONSWAP WAVE SPECTRUM
// Based on Tysse & Egeland's research on vessel motion
// =============================================================================

class JONSWAPSpectrum {
    constructor(Hs = 2.0, Tp = 8.0, gamma = 3.3) {
        this.Hs = Hs;          // Significant wave height (m)
        this.Tp = Tp;          // Peak period (s)
        this.gamma = gamma;    // Peak enhancement factor
        this.wp = 2 * Math.PI / Tp; // Peak angular frequency

        // Generate wave components
        this.waveComponents = this.generateWaveComponents(32);
    }

    // JONSWAP spectral density
    S(omega) {
        const wp = this.wp;
        const Hs = this.Hs;
        const gamma = this.gamma;

        const sigma = omega <= wp ? 0.07 : 0.09;
        const alpha = 0.0081; // Phillips constant (modified for JONSWAP)

        const a = Math.exp(-1.25 * Math.pow(wp / omega, 4));
        const b = Math.pow(omega, -5);
        const r = Math.exp(-Math.pow(omega - wp, 2) / (2 * Math.pow(sigma * wp, 2)));
        const gammaFactor = Math.pow(gamma, r);

        // Scale to match Hs
        const scale = (Hs * Hs) / 16;

        return scale * alpha * b * a * gammaFactor;
    }

    generateWaveComponents(N) {
        const components = [];
        const wMin = 0.3;
        const wMax = 2.5;
        const dw = (wMax - wMin) / N;

        for (let i = 0; i < N; i++) {
            const w = wMin + (i + 0.5) * dw;
            const S_w = this.S(w);
            const amplitude = Math.sqrt(2 * S_w * dw);
            const phase = Math.random() * 2 * Math.PI;
            const direction = (Math.random() - 0.5) * 0.5; // Spread around main direction

            components.push({
                omega: w,
                amplitude: amplitude,
                phase: phase,
                direction: direction,
                k: w * w / CONFIG.physics.gravity // Deep water dispersion
            });
        }

        return components;
    }

    // Get wave elevation at position and time
    getElevation(x, y, t) {
        let eta = 0;
        for (const comp of this.waveComponents) {
            const kx = comp.k * Math.cos(comp.direction);
            const ky = comp.k * Math.sin(comp.direction);
            eta += comp.amplitude * Math.cos(kx * x + ky * y - comp.omega * t + comp.phase);
        }
        return eta;
    }

    // Get wave slope (for vessel pitch/roll)
    getSlope(x, y, t) {
        let dEtaDx = 0;
        let dEtaDy = 0;

        for (const comp of this.waveComponents) {
            const kx = comp.k * Math.cos(comp.direction);
            const ky = comp.k * Math.sin(comp.direction);
            const sinArg = Math.sin(kx * x + ky * y - comp.omega * t + comp.phase);

            dEtaDx -= comp.amplitude * kx * sinArg;
            dEtaDy -= comp.amplitude * ky * sinArg;
        }

        return { dEtaDx, dEtaDy };
    }

    update(Hs, Tp) {
        if (this.Hs !== Hs || this.Tp !== Tp) {
            this.Hs = Hs;
            this.Tp = Tp;
            this.wp = 2 * Math.PI / Tp;
            this.waveComponents = this.generateWaveComponents(32);
        }
    }
}

// =============================================================================
// VESSEL DYNAMICS
// Models vessel response to waves using RAO approach
// =============================================================================

class VesselDynamics {
    constructor(waveSpectrum) {
        this.spectrum = waveSpectrum;

        // Natural periods (simplified model)
        this.Tn_roll = 12;   // Natural roll period (s)
        this.Tn_pitch = 8;   // Natural pitch period (s)
        this.Tn_heave = 7;   // Natural heave period (s)

        // Damping ratios
        this.zeta_roll = 0.1;
        this.zeta_pitch = 0.15;
        this.zeta_heave = 0.2;

        // Current state
        this.roll = 0;
        this.pitch = 0;
        this.heave = 0;

        // State derivatives for filtering
        this.rollVel = 0;
        this.pitchVel = 0;
        this.heaveVel = 0;
    }

    // Simple RAO-based response (2nd order filter)
    update(dt, t) {
        // Get wave excitation at vessel position
        const waveHeight = this.spectrum.getElevation(0, 0, t);
        const slope = this.spectrum.getSlope(0, 0, t);

        // Roll response (excited by wave slope perpendicular to vessel)
        const rollExcitation = slope.dEtaDy * 15; // Scale to degrees
        this.updateDOF('roll', rollExcitation, dt, this.Tn_roll, this.zeta_roll);

        // Pitch response (excited by wave slope along vessel)
        const pitchExcitation = slope.dEtaDx * 8;
        this.updateDOF('pitch', pitchExcitation, dt, this.Tn_pitch, this.zeta_pitch);

        // Heave response (follows wave with phase lag)
        const heaveExcitation = waveHeight * 0.8;
        this.updateDOF('heave', heaveExcitation, dt, this.Tn_heave, this.zeta_heave);

        return {
            roll: this.roll,
            pitch: this.pitch,
            heave: this.heave
        };
    }

    updateDOF(dof, excitation, dt, Tn, zeta) {
        const wn = 2 * Math.PI / Tn;
        const pos = this[dof];
        const vel = this[dof + 'Vel'];

        // 2nd order dynamics: x'' + 2*zeta*wn*x' + wn^2*x = wn^2*u
        const acc = wn * wn * (excitation - pos) - 2 * zeta * wn * vel;

        // Euler integration
        this[dof + 'Vel'] += acc * dt;
        this[dof] += this[dof + 'Vel'] * dt;
    }
}

// =============================================================================
// PAYLOAD PENDULUM DYNAMICS
// Spherical pendulum model for crane payload
// =============================================================================

class PayloadDynamics {
    constructor() {
        this.theta = 0;      // Angle in x-z plane
        this.phi = 0;        // Angle in y-z plane
        this.thetaDot = 0;
        this.phiDot = 0;

        this.cableLength = 15;
        this.damping = 0.05;

        // Anti-sway control
        this.antiSwayEnabled = true;
        this.antiSwayGain = 2.0;
    }

    update(dt, craneAcceleration, g = CONFIG.physics.gravity) {
        const L = this.cableLength;

        // Excitation from crane tip acceleration
        const exciteX = craneAcceleration.x / L;
        const exciteY = craneAcceleration.y / L;

        // Natural frequency
        const omega_n = Math.sqrt(g / L);

        // Anti-sway control (input shaping / feedback)
        let controlX = 0;
        let controlY = 0;

        if (this.antiSwayEnabled) {
            controlX = -this.antiSwayGain * (this.theta + this.thetaDot / omega_n);
            controlY = -this.antiSwayGain * (this.phi + this.phiDot / omega_n);
        }

        // Equations of motion (linearized spherical pendulum)
        const thetaAcc = -omega_n * omega_n * this.theta - 2 * this.damping * omega_n * this.thetaDot + exciteX + controlX;
        const phiAcc = -omega_n * omega_n * this.phi - 2 * this.damping * omega_n * this.phiDot + exciteY + controlY;

        // Integration
        this.thetaDot += thetaAcc * dt;
        this.phiDot += phiAcc * dt;
        this.theta += this.thetaDot * dt;
        this.phi += this.phiDot * dt;

        // Clamp angles
        this.theta = Math.max(-0.5, Math.min(0.5, this.theta));
        this.phi = Math.max(-0.5, Math.min(0.5, this.phi));
    }

    getPayloadOffset() {
        const L = this.cableLength;
        return {
            x: L * Math.sin(this.theta),
            y: L * Math.sin(this.phi),
            z: -L * Math.cos(this.theta) * Math.cos(this.phi)
        };
    }

    setCableLength(length) {
        this.cableLength = length;
    }

    setAntiSway(enabled, gain) {
        this.antiSwayEnabled = enabled;
        this.antiSwayGain = gain;
    }
}

// =============================================================================
// HEAVE COMPENSATION CONTROLLER
// Active heave compensation based on Tysse & Egeland's work
// =============================================================================

class HeaveCompensation {
    constructor() {
        this.enabled = true;
        this.gain = 0.8;
        this.compensation = 0;
        this.velocity = 0;

        // Low-pass filter for smooth compensation
        this.filterAlpha = 0.1;
    }

    update(vesselHeave, vesselRoll, vesselPitch, cranePosition, dt) {
        if (!this.enabled) {
            this.compensation = 0;
            return 0;
        }

        // Calculate heave at crane tip due to vessel motion
        const rollRad = vesselRoll * Math.PI / 180;
        const pitchRad = vesselPitch * Math.PI / 180;

        // Heave at crane position due to roll and pitch
        const heaveFromRoll = cranePosition.y * Math.sin(rollRad);
        const heaveFromPitch = cranePosition.x * Math.sin(pitchRad);
        const totalHeave = vesselHeave + heaveFromRoll + heaveFromPitch;

        // Target compensation (negative to cancel vessel motion)
        const target = -totalHeave * this.gain;

        // Low-pass filter
        this.compensation += this.filterAlpha * (target - this.compensation);

        return this.compensation;
    }

    setEnabled(enabled) {
        this.enabled = enabled;
    }

    setGain(gain) {
        this.gain = gain;
    }
}

// =============================================================================
// THREE.JS SCENE SETUP
// =============================================================================

let scene, camera, renderer, controls;
let water, sky, sun;
let vessel, crane, payload, cable;
let waveSpectrum, vesselDynamics, payloadDynamics, heaveCompensation;

// Animation state
let time = 0;
let previousCraneTipPosition = new THREE.Vector3();

// UI Elements
const ui = {
    waveHeight: null,
    wavePeriod: null,
    waveDirection: null,
    craneSlew: null,
    boomLuff: null,
    knuckleAngle: null,
    cableLength: null,
    heaveComp: null,
    antiSway: null,
    compGain: null,
};

// Crane state
const craneState = {
    slew: 0,
    boomLuff: 45,
    knuckleAngle: 30,
    cableLength: 15,
};

function init() {
    // Scene
    scene = new THREE.Scene();
    scene.fog = new THREE.Fog(0x87ceeb, 100, 1000);

    // Camera
    camera = new THREE.PerspectiveCamera(60, window.innerWidth / window.innerHeight, 0.1, 2000);
    camera.position.set(60, 30, 60);

    // Renderer
    renderer = new THREE.WebGLRenderer({
        canvas: document.getElementById('canvas'),
        antialias: true
    });
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 0.5;

    // Controls
    controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 5, 0);
    controls.minDistance = 20;
    controls.maxDistance = 200;
    controls.maxPolarAngle = Math.PI * 0.5;
    controls.update();

    // Initialize physics systems
    waveSpectrum = new JONSWAPSpectrum(2.0, 8.0);
    vesselDynamics = new VesselDynamics(waveSpectrum);
    payloadDynamics = new PayloadDynamics();
    heaveCompensation = new HeaveCompensation();

    // Create scene elements
    createSky();
    createOcean();
    createVessel();
    createCrane();
    createLighting();

    // Setup UI
    setupUI();

    // Handle resize
    window.addEventListener('resize', onWindowResize);
    window.addEventListener('keydown', onKeyDown);

    // Start animation
    animate();
}

function createSky() {
    sky = new Sky();
    sky.scale.setScalar(10000);
    scene.add(sky);

    sun = new THREE.Vector3();

    const skyUniforms = sky.material.uniforms;
    skyUniforms['turbidity'].value = 10;
    skyUniforms['rayleigh'].value = 2;
    skyUniforms['mieCoefficient'].value = 0.005;
    skyUniforms['mieDirectionalG'].value = 0.8;

    // Sun position
    const phi = THREE.MathUtils.degToRad(90 - 30);
    const theta = THREE.MathUtils.degToRad(180);
    sun.setFromSphericalCoords(1, phi, theta);

    skyUniforms['sunPosition'].value.copy(sun);
}

function createOcean() {
    const waterGeometry = new THREE.PlaneGeometry(2000, 2000, 256, 256);

    water = new Water(waterGeometry, {
        textureWidth: 512,
        textureHeight: 512,
        waterNormals: new THREE.TextureLoader().load(
            'https://threejs.org/examples/textures/waternormals.jpg',
            (texture) => {
                texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
            }
        ),
        sunDirection: new THREE.Vector3(),
        sunColor: 0xffffff,
        waterColor: 0x001e3d,
        distortionScale: 3.7,
        fog: scene.fog !== undefined
    });

    water.rotation.x = -Math.PI / 2;
    water.position.y = 0;
    scene.add(water);

    water.material.uniforms['sunDirection'].value.copy(sun).normalize();
}

function createVessel() {
    vessel = new THREE.Group();

    // Hull - more detailed shape
    const hullShape = new THREE.Shape();
    const L = CONFIG.vessel.length;
    const W = CONFIG.vessel.width;

    // Create hull outline (top view)
    hullShape.moveTo(-L/2, 0);
    hullShape.quadraticCurveTo(-L/2.2, W/2, -L/4, W/2);
    hullShape.lineTo(L/3, W/2);
    hullShape.quadraticCurveTo(L/2, W/3, L/2, 0);
    hullShape.quadraticCurveTo(L/2, -W/3, L/3, -W/2);
    hullShape.lineTo(-L/4, -W/2);
    hullShape.quadraticCurveTo(-L/2.2, -W/2, -L/2, 0);

    const hullGeometry = new THREE.ExtrudeGeometry(hullShape, {
        depth: CONFIG.vessel.height,
        bevelEnabled: false
    });
    hullGeometry.rotateX(-Math.PI / 2);
    hullGeometry.translate(0, -CONFIG.vessel.draft, 0);

    const hullMaterial = new THREE.MeshStandardMaterial({
        color: 0x2a3f5f,
        metalness: 0.3,
        roughness: 0.7
    });

    const hull = new THREE.Mesh(hullGeometry, hullMaterial);
    vessel.add(hull);

    // Deck
    const deckGeometry = new THREE.BoxGeometry(L * 0.9, 0.5, W * 0.85);
    const deckMaterial = new THREE.MeshStandardMaterial({
        color: 0x4a5a6a,
        metalness: 0.2,
        roughness: 0.8
    });
    const deck = new THREE.Mesh(deckGeometry, deckMaterial);
    deck.position.y = CONFIG.vessel.height - CONFIG.vessel.draft;
    vessel.add(deck);

    // Superstructure (bridge)
    const bridgeGeometry = new THREE.BoxGeometry(15, 10, 12);
    const bridgeMaterial = new THREE.MeshStandardMaterial({
        color: 0xd4d4d4,
        metalness: 0.4,
        roughness: 0.5
    });
    const bridge = new THREE.Mesh(bridgeGeometry, bridgeMaterial);
    bridge.position.set(-L/3, CONFIG.vessel.height - CONFIG.vessel.draft + 5, 0);
    vessel.add(bridge);

    // Bridge windows
    const windowMaterial = new THREE.MeshStandardMaterial({
        color: 0x1a3a5a,
        metalness: 0.8,
        roughness: 0.2
    });
    for (let i = -2; i <= 2; i++) {
        const windowGeom = new THREE.BoxGeometry(0.2, 3, 2);
        const window = new THREE.Mesh(windowGeom, windowMaterial);
        window.position.set(-L/3 + 7.6, CONFIG.vessel.height - CONFIG.vessel.draft + 7, i * 2.5);
        vessel.add(window);
    }

    // Radar mast
    const mastGeometry = new THREE.CylinderGeometry(0.3, 0.4, 8, 8);
    const mastMaterial = new THREE.MeshStandardMaterial({ color: 0x888888 });
    const mast = new THREE.Mesh(mastGeometry, mastMaterial);
    mast.position.set(-L/3, CONFIG.vessel.height - CONFIG.vessel.draft + 14, 0);
    vessel.add(mast);

    // Railings
    const railMaterial = new THREE.MeshStandardMaterial({ color: 0xcccccc });
    const railGeometry = new THREE.CylinderGeometry(0.05, 0.05, 1.2, 8);

    for (let x = -L/2 + 5; x < L/2 - 5; x += 3) {
        for (let side of [-1, 1]) {
            const rail = new THREE.Mesh(railGeometry, railMaterial);
            rail.position.set(x, CONFIG.vessel.height - CONFIG.vessel.draft + 0.85, side * W/2 * 0.85);
            vessel.add(rail);
        }
    }

    scene.add(vessel);
}

function createCrane() {
    crane = new THREE.Group();

    // Materials
    const craneMaterial = new THREE.MeshStandardMaterial({
        color: 0xf5a623,
        metalness: 0.6,
        roughness: 0.4
    });

    const darkMaterial = new THREE.MeshStandardMaterial({
        color: 0x333333,
        metalness: 0.5,
        roughness: 0.5
    });

    // Crane base (pedestal)
    const baseGeometry = new THREE.CylinderGeometry(
        CONFIG.crane.baseRadius,
        CONFIG.crane.baseRadius * 1.3,
        CONFIG.crane.baseHeight,
        16
    );
    const base = new THREE.Mesh(baseGeometry, craneMaterial);
    base.position.y = CONFIG.crane.baseHeight / 2;
    crane.add(base);

    // Slewing ring
    const slewRingGeom = new THREE.TorusGeometry(CONFIG.crane.baseRadius * 0.8, 0.2, 8, 24);
    const slewRing = new THREE.Mesh(slewRingGeom, darkMaterial);
    slewRing.rotation.x = Math.PI / 2;
    slewRing.position.y = CONFIG.crane.baseHeight;
    crane.add(slewRing);

    // Slewing part (rotates with crane)
    crane.slewGroup = new THREE.Group();
    crane.slewGroup.position.y = CONFIG.crane.baseHeight;
    crane.add(crane.slewGroup);

    // King post
    const kingPostGeom = new THREE.BoxGeometry(2, 4, 2);
    const kingPost = new THREE.Mesh(kingPostGeom, craneMaterial);
    kingPost.position.y = 2;
    crane.slewGroup.add(kingPost);

    // Main boom pivot
    crane.boomGroup = new THREE.Group();
    crane.boomGroup.position.y = 4;
    crane.slewGroup.add(crane.boomGroup);

    // Main boom (truss structure approximation)
    const mainBoomLength = CONFIG.crane.mainBoomLength;
    const boomGeom = new THREE.BoxGeometry(1.5, 1.5, mainBoomLength);
    const mainBoom = new THREE.Mesh(boomGeom, craneMaterial);
    mainBoom.position.z = mainBoomLength / 2;
    crane.boomGroup.add(mainBoom);

    // Boom lattice details
    for (let i = 0; i < mainBoomLength - 2; i += 2) {
        const latticeGeom = new THREE.BoxGeometry(1.6, 0.1, 0.1);
        const lattice = new THREE.Mesh(latticeGeom, darkMaterial);
        lattice.position.set(0, 0, i + 1);
        crane.boomGroup.add(lattice);
    }

    // Hydraulic cylinder for main boom
    const cylGeom1 = new THREE.CylinderGeometry(0.2, 0.25, 8, 8);
    const cylinder1 = new THREE.Mesh(cylGeom1, darkMaterial);
    cylinder1.rotation.x = Math.PI / 4;
    cylinder1.position.set(0, -1, 3);
    crane.boomGroup.add(cylinder1);

    // Knuckle boom pivot
    crane.knuckleGroup = new THREE.Group();
    crane.knuckleGroup.position.z = mainBoomLength;
    crane.boomGroup.add(crane.knuckleGroup);

    // Knuckle boom
    const knuckleBoomLength = CONFIG.crane.knuckleBoomLength;
    const knuckleGeom = new THREE.BoxGeometry(1.2, 1.2, knuckleBoomLength);
    const knuckleBoom = new THREE.Mesh(knuckleGeom, craneMaterial);
    knuckleBoom.position.z = knuckleBoomLength / 2;
    crane.knuckleGroup.add(knuckleBoom);

    // Knuckle hydraulic cylinder
    const cylGeom2 = new THREE.CylinderGeometry(0.15, 0.2, 5, 8);
    const cylinder2 = new THREE.Mesh(cylGeom2, darkMaterial);
    cylinder2.rotation.x = -Math.PI / 3;
    cylinder2.position.set(0, 1, 2);
    crane.knuckleGroup.add(cylinder2);

    // Winch at boom tip
    crane.winchPosition = new THREE.Group();
    crane.winchPosition.position.z = knuckleBoomLength;
    crane.knuckleGroup.add(crane.winchPosition);

    const winchGeom = new THREE.CylinderGeometry(0.4, 0.4, 1, 12);
    const winch = new THREE.Mesh(winchGeom, darkMaterial);
    winch.rotation.z = Math.PI / 2;
    crane.winchPosition.add(winch);

    // Position crane on vessel
    crane.position.set(15, CONFIG.vessel.height - CONFIG.vessel.draft + 0.25, 0);
    vessel.add(crane);

    // Create cable and payload
    createCableAndPayload();
}

function createCableAndPayload() {
    // Cable
    const cableGeometry = new THREE.BufferGeometry();
    const cablePositions = new Float32Array(6); // 2 points
    cableGeometry.setAttribute('position', new THREE.BufferAttribute(cablePositions, 3));

    const cableMaterial = new THREE.LineBasicMaterial({ color: 0x222222, linewidth: 2 });
    cable = new THREE.Line(cableGeometry, cableMaterial);
    scene.add(cable);

    // Payload (container/hook)
    payload = new THREE.Group();

    // Hook block
    const hookBlockGeom = new THREE.BoxGeometry(1.5, 1, 1.5);
    const hookBlockMat = new THREE.MeshStandardMaterial({ color: 0x444444, metalness: 0.7 });
    const hookBlock = new THREE.Mesh(hookBlockGeom, hookBlockMat);
    payload.add(hookBlock);

    // Hook
    const hookCurve = new THREE.CatmullRomCurve3([
        new THREE.Vector3(0, -0.5, 0),
        new THREE.Vector3(0, -1.5, 0),
        new THREE.Vector3(0.5, -2, 0),
        new THREE.Vector3(0.8, -1.5, 0),
        new THREE.Vector3(0.3, -1, 0)
    ]);
    const hookGeom = new THREE.TubeGeometry(hookCurve, 20, 0.15, 8, false);
    const hookMat = new THREE.MeshStandardMaterial({ color: 0xf5a623, metalness: 0.6 });
    const hook = new THREE.Mesh(hookGeom, hookMat);
    payload.add(hook);

    // Payload mass (container)
    const containerGeom = new THREE.BoxGeometry(4, 2.5, 2);
    const containerMat = new THREE.MeshStandardMaterial({ color: 0xc0392b, roughness: 0.8 });
    const container = new THREE.Mesh(containerGeom, containerMat);
    container.position.y = -3.5;
    payload.add(container);

    scene.add(payload);
}

function createLighting() {
    // Ambient light
    const ambient = new THREE.AmbientLight(0x404060, 0.4);
    scene.add(ambient);

    // Directional light (sun)
    const sunLight = new THREE.DirectionalLight(0xffffff, 1.5);
    sunLight.position.set(100, 100, 50);
    sunLight.castShadow = true;
    sunLight.shadow.mapSize.width = 2048;
    sunLight.shadow.mapSize.height = 2048;
    scene.add(sunLight);

    // Hemisphere light for sky/ground
    const hemi = new THREE.HemisphereLight(0x87ceeb, 0x1e4d6b, 0.6);
    scene.add(hemi);
}

// =============================================================================
// UI SETUP
// =============================================================================

function setupUI() {
    // Get UI elements
    ui.waveHeight = document.getElementById('waveHeight');
    ui.wavePeriod = document.getElementById('wavePeriod');
    ui.waveDirection = document.getElementById('waveDirection');
    ui.craneSlew = document.getElementById('craneSlew');
    ui.boomLuff = document.getElementById('boomLuff');
    ui.knuckleAngle = document.getElementById('knuckleAngle');
    ui.cableLength = document.getElementById('cableLength');
    ui.heaveComp = document.getElementById('heaveComp');
    ui.antiSway = document.getElementById('antiSway');
    ui.compGain = document.getElementById('compGain');

    // Wave controls
    ui.waveHeight.addEventListener('input', (e) => {
        document.getElementById('waveHeightValue').textContent = parseFloat(e.target.value).toFixed(1) + ' m';
        waveSpectrum.update(parseFloat(e.target.value), parseFloat(ui.wavePeriod.value));
    });

    ui.wavePeriod.addEventListener('input', (e) => {
        document.getElementById('wavePeriodValue').textContent = parseFloat(e.target.value).toFixed(1) + ' s';
        waveSpectrum.update(parseFloat(ui.waveHeight.value), parseFloat(e.target.value));
    });

    ui.waveDirection.addEventListener('input', (e) => {
        document.getElementById('waveDirectionValue').textContent = e.target.value + '°';
    });

    // Crane controls
    ui.craneSlew.addEventListener('input', (e) => {
        craneState.slew = parseFloat(e.target.value);
        document.getElementById('craneSlewValue').textContent = e.target.value + '°';
    });

    ui.boomLuff.addEventListener('input', (e) => {
        craneState.boomLuff = parseFloat(e.target.value);
        document.getElementById('boomLuffValue').textContent = e.target.value + '°';
    });

    ui.knuckleAngle.addEventListener('input', (e) => {
        craneState.knuckleAngle = parseFloat(e.target.value);
        document.getElementById('knuckleAngleValue').textContent = e.target.value + '°';
    });

    ui.cableLength.addEventListener('input', (e) => {
        craneState.cableLength = parseFloat(e.target.value);
        payloadDynamics.setCableLength(craneState.cableLength);
        document.getElementById('cableLengthValue').textContent = parseFloat(e.target.value).toFixed(1) + ' m';
    });

    // Compensation controls
    ui.heaveComp.addEventListener('change', (e) => {
        heaveCompensation.setEnabled(e.target.checked);
    });

    ui.antiSway.addEventListener('change', (e) => {
        payloadDynamics.setAntiSway(e.target.checked, payloadDynamics.antiSwayGain);
    });

    ui.compGain.addEventListener('input', (e) => {
        const gain = parseFloat(e.target.value);
        heaveCompensation.setGain(gain);
        payloadDynamics.antiSwayGain = gain * 2.5;
        document.getElementById('compGainValue').textContent = gain.toFixed(2);
    });

    // Reset button
    document.getElementById('resetBtn').addEventListener('click', resetSimulation);
}

function resetSimulation() {
    // Reset physics
    payloadDynamics.theta = 0;
    payloadDynamics.phi = 0;
    payloadDynamics.thetaDot = 0;
    payloadDynamics.phiDot = 0;

    vesselDynamics.roll = 0;
    vesselDynamics.pitch = 0;
    vesselDynamics.heave = 0;
    vesselDynamics.rollVel = 0;
    vesselDynamics.pitchVel = 0;
    vesselDynamics.heaveVel = 0;

    // Reset crane position
    craneState.slew = 0;
    craneState.boomLuff = 45;
    craneState.knuckleAngle = 30;
    craneState.cableLength = 15;

    // Update UI
    ui.craneSlew.value = 0;
    ui.boomLuff.value = 45;
    ui.knuckleAngle.value = 30;
    ui.cableLength.value = 15;

    document.getElementById('craneSlewValue').textContent = '0°';
    document.getElementById('boomLuffValue').textContent = '45°';
    document.getElementById('knuckleAngleValue').textContent = '30°';
    document.getElementById('cableLengthValue').textContent = '15.0 m';

    time = 0;
}

function onWindowResize() {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
}

function onKeyDown(e) {
    if (e.key === 'h' || e.key === 'H') {
        document.getElementById('info-panel').classList.toggle('hidden');
    }
}

// =============================================================================
// ANIMATION LOOP
// =============================================================================

function animate() {
    requestAnimationFrame(animate);

    const dt = 0.016; // Fixed timestep for physics
    time += dt;

    // Update water animation
    water.material.uniforms['time'].value = time;

    // Update vessel dynamics
    const vesselMotion = vesselDynamics.update(dt, time);

    // Apply vessel motion
    vessel.rotation.z = vesselMotion.roll * Math.PI / 180;
    vessel.rotation.x = vesselMotion.pitch * Math.PI / 180;
    vessel.position.y = vesselMotion.heave;

    // Update crane angles
    crane.slewGroup.rotation.y = craneState.slew * Math.PI / 180;
    crane.boomGroup.rotation.x = -craneState.boomLuff * Math.PI / 180;
    crane.knuckleGroup.rotation.x = craneState.knuckleAngle * Math.PI / 180;

    // Calculate crane tip world position
    const craneTipLocal = new THREE.Vector3(0, 0, 0);
    crane.winchPosition.localToWorld(craneTipLocal);

    // Calculate crane tip acceleration (for payload excitation)
    const craneTipVelocity = craneTipLocal.clone().sub(previousCraneTipPosition).divideScalar(dt);
    const craneAcceleration = {
        x: (craneTipVelocity.x - (crane.prevVelocity?.x || 0)) / dt,
        y: (craneTipVelocity.z - (crane.prevVelocity?.z || 0)) / dt
    };
    crane.prevVelocity = { x: craneTipVelocity.x, z: craneTipVelocity.z };
    previousCraneTipPosition.copy(craneTipLocal);

    // Heave compensation
    const craneWorldPos = new THREE.Vector3();
    crane.getWorldPosition(craneWorldPos);
    const heaveComp = heaveCompensation.update(
        vesselMotion.heave,
        vesselMotion.roll,
        vesselMotion.pitch,
        craneWorldPos,
        dt
    );

    // Update payload dynamics
    payloadDynamics.update(dt, craneAcceleration);
    const payloadOffset = payloadDynamics.getPayloadOffset();

    // Update cable and payload position
    const cableStart = craneTipLocal.clone();
    const cableEnd = craneTipLocal.clone();
    cableEnd.x += payloadOffset.x;
    cableEnd.y += payloadOffset.z + heaveComp; // Z offset becomes Y in world space
    cableEnd.z += payloadOffset.y;

    // Update cable geometry
    const positions = cable.geometry.attributes.position.array;
    positions[0] = cableStart.x;
    positions[1] = cableStart.y;
    positions[2] = cableStart.z;
    positions[3] = cableEnd.x;
    positions[4] = cableEnd.y;
    positions[5] = cableEnd.z;
    cable.geometry.attributes.position.needsUpdate = true;

    // Update payload position
    payload.position.copy(cableEnd);

    // Update UI displays
    updateDisplays(vesselMotion);

    // Render
    renderer.render(scene, camera);
}

function updateDisplays(vesselMotion) {
    document.getElementById('rollValue').textContent = vesselMotion.roll.toFixed(1) + '°';
    document.getElementById('pitchValue').textContent = vesselMotion.pitch.toFixed(1) + '°';
    document.getElementById('heaveValue').textContent = vesselMotion.heave.toFixed(2) + ' m';

    const swayX = (payloadDynamics.theta * 180 / Math.PI).toFixed(1);
    const swayY = (payloadDynamics.phi * 180 / Math.PI).toFixed(1);
    document.getElementById('swayXValue').textContent = swayX + '°';
    document.getElementById('swayYValue').textContent = swayY + '°';

    // Cable tension (simplified)
    const tension = 100 - Math.abs(payloadDynamics.theta * 20) - Math.abs(payloadDynamics.phi * 20);
    document.getElementById('tensionValue').textContent = Math.max(80, tension).toFixed(0) + '%';
}

// =============================================================================
// START APPLICATION
// =============================================================================

init();
