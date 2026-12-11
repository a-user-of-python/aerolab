import Foundation

// MARK: - Basic value types

struct Vec3: Codable, Equatable {
    var x: Double = 0
    var y: Double = 0
    var z: Double = 0

    static let zero = Vec3()
    var length: Double { (x * x + y * y + z * z).squareRoot() }
    var unit: Vec3 {
        let l = length
        guard l > 1e-12 else { return .zero }
        return Vec3(x: x / l, y: y / l, z: z / l)
    }
    static func + (a: Vec3, b: Vec3) -> Vec3 { Vec3(x: a.x + b.x, y: a.y + b.y, z: a.z + b.z) }
    static func - (a: Vec3, b: Vec3) -> Vec3 { Vec3(x: a.x - b.x, y: a.y - b.y, z: a.z - b.z) }
    static func * (a: Vec3, s: Double) -> Vec3 { Vec3(x: a.x * s, y: a.y * s, z: a.z * s) }
    func dot(_ b: Vec3) -> Double { x * b.x + y * b.y + z * b.z }
    func cross(_ b: Vec3) -> Vec3 {
        Vec3(x: y * b.z - z * b.y, y: z * b.x - x * b.z, z: x * b.y - y * b.x)
    }
}

// Coordinate convention used everywhere in the app (documented in Learn),
// matching the core exactly: +X aft (nose toward -X), +Y UP, +Z
// starboard / along the span. Gravity therefore acts in -Y, pitch is
// rotation about Z, yaw about Y, roll about X.
// The wind vector is the velocity of the air relative to the object, so at
// zero angle of attack it points in +X (nose to tail). Positive AoA (nose
// up) gives it a +Y (upward) component in the body frame, as in the core
// VLM: at zero yaw, wind = V * (cos AoA, sin AoA, 0). Positive yaw
// (sideslip) gives it a +Z (starboard) component. The form below keeps
// atan2(vy, vx) = AoA at any yaw.
func windVector(speed: Double, aoaDeg: Double, yawDeg: Double) -> Vec3 {
    let a = aoaDeg * Double.pi / 180.0
    let b = yawDeg * Double.pi / 180.0
    return Vec3(x: speed * cos(a) * cos(b),
                y: speed * sin(a) * cos(b),
                z: speed * sin(b))
}

/// Orthonormal wind axes for decomposing a force: drag along the wind,
/// lift perpendicular to the wind in the upward (+Y) sense, side
/// perpendicular to both. At zero yaw these are exactly
/// drag = (cos AoA, sin AoA, 0), lift = (-sin AoA, cos AoA, 0),
/// side = (0, 0, 1), so side force is the +Z (starboard) component.
/// (Same construction as the core's diag Cl/Cd and the web app.)
struct WindAxes {
    var drag: Vec3
    var lift: Vec3
    var side: Vec3
}

func windAxes(_ wind: Vec3) -> WindAxes {
    let drag = wind.length > 1e-12 ? wind.unit : Vec3(x: 1, y: 0, z: 0)
    // side = drag x up; degenerate only for (near-)vertical wind.
    var side = drag.cross(Vec3(x: 0, y: 1, z: 0))
    side = side.length > 1e-9 ? side.unit : Vec3(x: 0, y: 0, z: 1)
    let lift = side.cross(drag).unit
    return WindAxes(drag: drag, lift: lift, side: side)
}

// Direction from azimuth/elevation for airflow sources, in the same
// frame: azimuth 0 = +X (aft), positive toward +Z (starboard), measured
// in the XZ plane; elevation positive toward +Y (up).
func directionVector(azimuthDeg: Double, elevationDeg: Double) -> Vec3 {
    let az = azimuthDeg * Double.pi / 180.0
    let el = elevationDeg * Double.pi / 180.0
    return Vec3(x: cos(el) * cos(az), y: sin(el), z: cos(el) * sin(az))
}

// MARK: - User-configurable inputs

struct AirSource: Identifiable, Codable, Equatable {
    var id = UUID()
    var name: String = "Source"
    var azimuthDeg: Double = 0
    var elevationDeg: Double = 0
    var speed: Double = 20
    var center: Vec3 = .zero
    var radius: Double = 0.5   // <= 0 means a global inlet in the core API
    var direction: Vec3 { directionVector(azimuthDeg: azimuthDeg, elevationDeg: elevationDeg) }
}

struct PointForce: Identifiable, Codable, Equatable {
    var id = UUID()
    var name: String = "Force"
    var force: Vec3 = Vec3(x: 0, y: -10, z: 0)   // default: 10 N downward (-Y)
    var position: Vec3 = .zero
}

struct EnvironmentSettings: Codable, Equatable {
    var useISA: Bool = true
    var altitudeM: Double = 0
    var rho: Double = 1.225
    var temperatureK: Double = 288.15
    var pressurePa: Double = 101325
    var mu: Double = 1.81e-5
    var speed: Double = 25
    var aoaDeg: Double = 4
    var yawDeg: Double = 0
}

struct WingParams: Codable, Equatable {
    var span: Double = 2.0
    var rootChord: Double = 0.35
    var tipChord: Double = 0.22
    var sweepDeg: Double = 5
    var dihedralDeg: Double = 3
    var naca: String = "2412"
    var cdProfile: Double = 0.008
    var meanChord: Double { (rootChord + tipChord) / 2.0 }
    var area: Double { span * meanChord }
    var aspectRatio: Double { meanChord > 0 ? span / meanChord : 0 }
}

enum LBMGridPreset: String, Codable, CaseIterable, Identifiable {
    case quick, standard, advanced, high
    var id: String { rawValue }
    var label: String {
        switch self {
        case .quick: return "Quick"
        case .standard: return "Standard"
        case .advanced: return "Advanced"
        case .high: return "High"
        }
    }
    var dims: (Int, Int, Int) {
        switch self {
        case .quick: return (96, 64, 64)
        case .standard: return (128, 96, 96)
        case .advanced: return (192, 128, 128)
        case .high: return (256, 160, 160)
        }
    }
    var defaultSteps: Int {
        switch self {
        case .quick: return 800
        case .standard: return 1200
        case .advanced: return 1500
        case .high: return 2000
        }
    }
    var cellCount: Int { dims.0 * dims.1 * dims.2 }
    var fieldMegabytes: Double { Double(cellCount) * 4.0 * 4.0 / 1_000_000.0 }
}

struct SolverSettings: Codable, Equatable {
    var level: Int = 2                 // 1 basic, 2 panel/VLM/section, 3 LBM
    var lbmPreset: LBMGridPreset = .standard
    var lbmSteps: Int = 1200
    var refAreaOverride: Double = 0    // 0 = automatic
    var refLengthOverride: Double = 0  // 0 = automatic
    var level1Cl: Double = 0.5
    var level1Cd: Double = 0.03
}

struct FlyInputs: Codable, Equatable {
    var massKg: Double = 3.0
    var wingArea: Double = 0.57
    var thrustN: Double = 25
    var cgXFromLE: Double = 0.09
    var mac: Double = 0.29
    var neutralPointXFromLE: Double = 0.13
    var clMax: Double = 1.2
    var propEfficiency: Double = 0.75
    var useResultCoefficients: Bool = true
    var manualCl: Double = 0.6
    var manualCd: Double = 0.04
}

enum ColorMode: String, Codable, CaseIterable, Identifiable {
    case solid, cp, velocity, pressure
    var id: String { rawValue }
    var label: String {
        switch self {
        case .solid: return "Solid"
        case .cp: return "Cp"
        case .velocity: return "Velocity"
        case .pressure: return "Pressure"
        }
    }
    var unit: String {
        switch self {
        case .solid: return ""
        case .cp: return "Cp (-)"
        case .velocity: return "m/s"
        case .pressure: return "Pa"
        }
    }
}

/// Rotation matrix R = Rz * Ry * Rx (same order as the Metal model matrix),
/// applied to a vector; inverse=true applies R^T (world -> body).
func placementRotate(_ v: Vec3, rotationDeg: Vec3, inverse: Bool) -> Vec3 {
    func rx(_ v: Vec3, _ d: Double) -> Vec3 {
        let a = d * Double.pi / 180, c = cos(a), s = sin(a)
        return Vec3(x: v.x, y: v.y * c - v.z * s, z: v.y * s + v.z * c)
    }
    func ry(_ v: Vec3, _ d: Double) -> Vec3 {
        let a = d * Double.pi / 180, c = cos(a), s = sin(a)
        return Vec3(x: v.x * c + v.z * s, y: v.y, z: -v.x * s + v.z * c)
    }
    func rz(_ v: Vec3, _ d: Double) -> Vec3 {
        let a = d * Double.pi / 180, c = cos(a), s = sin(a)
        return Vec3(x: v.x * c - v.y * s, y: v.x * s + v.y * c, z: v.z)
    }
    if inverse {
        return rx(ry(rz(v, -rotationDeg.z), -rotationDeg.y), -rotationDeg.x)
    }
    return rz(ry(rx(v, rotationDeg.x), rotationDeg.y), rotationDeg.z)
}

struct Placement: Codable, Equatable {
    var position: Vec3 = .zero
    // Euler XYZ. Rotation/scale/position all feed the solvers (wind is
    // rotated into the body frame; forces scale with area). X = roll,
    // Y = yaw (about the up axis), Z = pitch (about the span axis).
    var rotationDeg: Vec3 = .zero
    var scale: Double = 1.0
}

// MARK: - Results

struct AeroResults: Codable, Equatable {
    var solverLabel: String = ""
    var assumptions: String = ""
    var coefficientProvenance: String = ""
    var force: Vec3 = .zero          // force by air on object, N
    var moment: Vec3 = .zero         // about mesh centroid, N*m
    var lift: Double = 0
    var drag: Double = 0
    var sideForce: Double = 0
    var cl: Double = 0
    var cd: Double = 0
    var cm: Double = 0
    var q: Double = 0                // dynamic pressure, Pa
    var reynolds: Double = 0
    var mach: Double = 0
    var refArea: Double = 0
    var refLength: Double = 0
    var windSpeed: Double = 0
    var aoaDeg: Double = 0
    var diagnostics: [String] = []
    var warning: String? = nil
    // True when lift/Cl above come from the panel method, which has no
    // wake/Kutta condition: wing lift is ~0 by construction and the VLM
    // diagnostic is the lift estimate to use. Optional so project files
    // saved before this field existed still decode.
    var panelLiftLimitation: Bool? = nil
}

struct SweepPoint: Identifiable, Equatable {
    var id = UUID()
    var x: Double
    var cl: Double
    var cd: Double
    var liftDrag: Double
    var lift: Double = 0
    var drag: Double = 0
    var q: Double = 0
}

struct FlyResult: Equatable {
    var verdictCode: Int = 0
    var lift: Double = 0
    var weight: Double = 0
    var liftOverWeight: Double = 0
    var minLevelSpeed: Double = 0
    var stallSpeed: Double = 0
    var drag: Double = 0
    var thrustRequired: Double = 0
    var powerRequired: Double = 0
    var glideRatio: Double = 0
    var glideAngleDeg: Double = 0
    var sinkRate: Double = 0
    var clUsed: Double = 0
    var cdUsed: Double = 0

    var verdict: String {
        switch verdictCode {
        case 1: return "Insufficient lift"
        case 2: return "Potentially capable"
        case 3: return "Adequate lift, insufficient thrust"
        case 4: return "Potentially unstable"
        case 5: return "Additional analysis required"
        default: return "Insufficient information"
        }
    }
    var verdictDetail: String {
        switch verdictCode {
        case 1: return "At this speed and Cl the wing cannot support the weight. Increase speed, wing area, or Cl (up to Cl max)."
        case 2: return "Lift supports the weight, thrust covers drag, and the CG is ahead of the neutral point. This is a screening result, not a flight clearance."
        case 3: return "The wing can lift the weight, but available thrust does not cover drag at this condition."
        case 4: return "The CG is at or behind the neutral point, so pitch stability is not expected. Move the CG forward (toward the nose, -X) or enlarge the tail."
        case 5: return "The inputs are close to a limit or outside the simple model. Run a solver level and check stall and stability margins."
        default: return "Fill in mass, wing area, speed, Cl, Cd and Cl max so the check has enough information."
        }
    }
}

// MARK: - Project file (JSON in Documents)

struct ProjectFile: Codable {
    var version: Int = 1
    var name: String = "Untitled"
    var savedAt: Date = Date()
    var environment = EnvironmentSettings()
    var wing = WingParams()
    var solver = SolverSettings()
    var fly = FlyInputs()
    var sources: [AirSource] = []
    var pointForces: [PointForce] = []
    var gravityOn: Bool = true
    var massKg: Double = 3.0
    var placement = Placement()
    var colorMode: ColorMode = .cp
    // Mesh: either a built-in sample or the imported file bytes (base64).
    var meshKind: String = "sample"        // "sample", "file", "none"
    var meshSampleKind: String = "wing"
    var meshScale: Double = 1.0
    var meshFileName: String = ""
    var meshFormat: String = ""
    var meshBase64: String = ""
    var lastResults: AeroResults? = nil
}

struct MeshStats: Equatable {
    var minB: Vec3 = .zero
    var maxB: Vec3 = .zero
    var surfaceArea: Double = 0
    var volume: Double = 0
    var centroid: Vec3 = .zero
    var components: Int = 0
    var degenerateTris: Int = 0
    var nonmanifoldEdges: Int = 0
    var boundaryEdges: Int = 0
    var watertight: Bool = false
    var vertexCount: Int = 0
    var triangleCount: Int = 0
    var size: Vec3 { maxB - minB }
    var maxDimension: Double { max(size.x, max(size.y, size.z)) }
}

struct CameraState: Equatable {
    // Azimuth is measured in the XZ (aft/starboard) plane from +X (eye
    // behind the tail, Rear view) toward +Z (eye to starboard, Side
    // view); 180 = eye ahead of the nose (Front view). Elevation is
    // above the XZ plane toward +Y (up); +89 = Top view. This matches
    // the web app's camera convention.
    var azimuthDeg: Double = -35
    var elevationDeg: Double = 22
    var distance: Double = 4.0
    var target: Vec3 = .zero

    /// Unit vector from the target toward the eye, in object axes.
    var eyeDirection: Vec3 {
        let az = azimuthDeg * Double.pi / 180.0
        let el = elevationDeg * Double.pi / 180.0
        return Vec3(x: cos(el) * cos(az), y: sin(el), z: cos(el) * sin(az))
    }
    /// World up for the look-at: +Y (up). Only if the eye is essentially
    /// exactly overhead (typed elevation 90; gestures/standard views
    /// clamp to 89) does +Y become parallel to the view direction, so
    /// fall back to -X (nose) as screen-up there.
    var upHint: Vec3 {
        abs(eyeDirection.y) > 0.9999 ? Vec3(x: -1, y: 0, z: 0)
                                     : Vec3(x: 0, y: 1, z: 0)
    }
}

// MARK: - Formatting helpers

func fmt(_ v: Double, _ digits: Int = 3) -> String {
    if !v.isFinite { return "—" }
    if v != 0 && (abs(v) >= 100000 || abs(v) < 0.0001) {
        return String(format: "%.\(max(digits - 1, 1))e", v)
    }
    return String(format: "%.\(digits)f", v)
}

// Five-stop engineering colour map (blue -> cyan -> green -> yellow -> red).
// t is clamped to 0...1. Returns RGB in 0...1.
func colorMap(_ tIn: Double) -> (Double, Double, Double) {
    let stops: [(Double, Double, Double)] = [
        (0.10, 0.25, 0.85), (0.05, 0.75, 0.90), (0.15, 0.80, 0.35),
        (0.98, 0.85, 0.15), (0.90, 0.15, 0.10),
    ]
    let t = min(max(tIn, 0), 1) * Double(stops.count - 1)
    let i = min(Int(t), stops.count - 2)
    let f = t - Double(i)
    let a = stops[i], b = stops[i + 1]
    return (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f, a.2 + (b.2 - a.2) * f)
}
