import SwiftUI
import MetalKit
import simd

// MARK: - Matrix helpers

func matPerspective(fovyDeg: Float, aspect: Float, near: Float, far: Float) -> float4x4 {
    let f = 1.0 / tan(fovyDeg * Float.pi / 360.0)
    var m = float4x4(0)
    m.columns.0 = SIMD4<Float>(f / aspect, 0, 0, 0)
    m.columns.1 = SIMD4<Float>(0, f, 0, 0)
    m.columns.2 = SIMD4<Float>(0, 0, far / (near - far), -1)
    m.columns.3 = SIMD4<Float>(0, 0, near * far / (near - far), 0)
    return m
}

func matLookAt(eye: SIMD3<Float>, center: SIMD3<Float>, up: SIMD3<Float>) -> float4x4 {
    let f = simd_normalize(center - eye)
    let s = simd_normalize(simd_cross(f, up))
    let u = simd_cross(s, f)
    var m = float4x4(1)
    m.columns.0 = SIMD4<Float>(s.x, u.x, -f.x, 0)
    m.columns.1 = SIMD4<Float>(s.y, u.y, -f.y, 0)
    m.columns.2 = SIMD4<Float>(s.z, u.z, -f.z, 0)
    m.columns.3 = SIMD4<Float>(-simd_dot(s, eye), -simd_dot(u, eye), simd_dot(f, eye), 1)
    return m
}

func matTranslation(_ t: Vec3) -> float4x4 {
    var m = float4x4(1)
    m.columns.3 = SIMD4<Float>(Float(t.x), Float(t.y), Float(t.z), 1)
    return m
}

func matScale(_ s: Double) -> float4x4 {
    var m = float4x4(1)
    m.columns.0.x = Float(s); m.columns.1.y = Float(s); m.columns.2.z = Float(s)
    return m
}

func matRotationX(_ deg: Double) -> float4x4 {
    let r = Float(deg * Double.pi / 180)
    var m = float4x4(1)
    m.columns.1 = SIMD4<Float>(0, cos(r), sin(r), 0)
    m.columns.2 = SIMD4<Float>(0, -sin(r), cos(r), 0)
    return m
}
func matRotationY(_ deg: Double) -> float4x4 {
    let r = Float(deg * Double.pi / 180)
    var m = float4x4(1)
    m.columns.0 = SIMD4<Float>(cos(r), 0, -sin(r), 0)
    m.columns.2 = SIMD4<Float>(sin(r), 0, cos(r), 0)
    return m
}
func matRotationZ(_ deg: Double) -> float4x4 {
    let r = Float(deg * Double.pi / 180)
    var m = float4x4(1)
    m.columns.0 = SIMD4<Float>(cos(r), sin(r), 0, 0)
    m.columns.1 = SIMD4<Float>(-sin(r), cos(r), 0, 0)
    return m
}

struct MeshUniforms {
    var mvp: float4x4
    var model: float4x4
    var lightDir: SIMD4<Float>
    var overrideColor: SIMD4<Float>  // w > 0.5 = use solid override (wireframe)
}
struct LineUniforms {
    var mvp: float4x4
}
struct ParticleUniforms {
    var mvp: float4x4
    var pointSize: Float
    var alpha: Float
    var pad: SIMD2<Float>
}
struct SliceUniforms {
    var mvp: float4x4
    var opacity: Float
    var pad: SIMD3<Float>
}

// MARK: - SwiftUI wrapper

struct MetalViewport: UIViewRepresentable {
    @ObservedObject var state: AppState

    func makeCoordinator() -> Coordinator { Coordinator(state: state) }

    func makeUIView(context: Context) -> MTKView {
        let view = MTKView()
        view.device = MTLCreateSystemDefaultDevice()
        view.colorPixelFormat = .bgra8Unorm
        view.depthStencilPixelFormat = .depth32Float
        view.clearColor = MTLClearColor(red: 0.07, green: 0.09, blue: 0.13, alpha: 1)
        view.preferredFramesPerSecond = 60
        view.isPaused = false
        view.enableSetNeedsDisplay = false
        view.delegate = context.coordinator.renderer
        context.coordinator.attachGestures(to: view)
        return view
    }

    func updateUIView(_ view: MTKView, context: Context) {
        context.coordinator.state = state
        context.coordinator.renderer.state = state
    }

    final class Coordinator: NSObject {
        var state: AppState
        let renderer: Renderer
        init(state: AppState) {
            self.state = state
            self.renderer = Renderer(state: state)
        }

        func attachGestures(to view: MTKView) {
            // One finger or Pencil: orbit.
            let orbit = UIPanGestureRecognizer(target: self, action: #selector(handleOrbit(_:)))
            orbit.minimumNumberOfTouches = 1
            orbit.maximumNumberOfTouches = 1
            orbit.allowedTouchTypes = [NSNumber(value: UITouch.TouchType.direct.rawValue),
                                       NSNumber(value: UITouch.TouchType.pencil.rawValue)]
            view.addGestureRecognizer(orbit)
            // Two fingers: pan.
            let pan = UIPanGestureRecognizer(target: self, action: #selector(handlePan(_:)))
            pan.minimumNumberOfTouches = 2
            pan.maximumNumberOfTouches = 2
            view.addGestureRecognizer(pan)
            // Pinch: zoom.
            let pinch = UIPinchGestureRecognizer(target: self, action: #selector(handlePinch(_:)))
            view.addGestureRecognizer(pinch)
        }

        @objc func handleOrbit(_ g: UIPanGestureRecognizer) {
            let t = g.translation(in: g.view)
            state.camera.azimuthDeg -= Double(t.x) * 0.35
            state.camera.elevationDeg = min(89, max(-89,
                state.camera.elevationDeg + Double(t.y) * 0.35))
            g.setTranslation(.zero, in: g.view)
        }

        @objc func handlePan(_ g: UIPanGestureRecognizer) {
            let t = g.translation(in: g.view)
            let cam = state.camera
            let scale = cam.distance * 0.0016
            // Screen basis in object axes (+Y up): forward is from the
            // eye toward the target, right = forward x upHint.
            let forward = cam.eyeDirection * -1
            var right = forward.cross(cam.upHint)
            right = right.length > 1e-9 ? right.unit : Vec3(x: 1, y: 0, z: 0)
            let upv = right.cross(forward).unit
            state.camera.target = cam.target
                - right * (Double(t.x) * scale)
                + upv * (Double(t.y) * scale)
            g.setTranslation(.zero, in: g.view)
        }

        @objc func handlePinch(_ g: UIPinchGestureRecognizer) {
            if g.state == .changed {
                let d = state.camera.distance / Double(g.scale)
                state.camera.distance = min(200, max(0.05, d))
                g.scale = 1
            }
        }
    }
}

// MARK: - Renderer

final class Renderer: NSObject, MTKViewDelegate {
    var state: AppState
    private var device: MTLDevice?
    private var queue: MTLCommandQueue?
    private var meshPipeline: MTLRenderPipelineState?
    private var linePipeline: MTLRenderPipelineState?
    private var particlePipeline: MTLRenderPipelineState?
    private var slicePipeline: MTLRenderPipelineState?
    private var depthState: MTLDepthStencilState?
    private var blendDepthState: MTLDepthStencilState?  // test, no write

    // Live CFD particles (v1.3). Positions are body-frame metres,
    // advected through the latest solver snapshot by aero_advect.
    private let maxParticles = 8000
    private var particleBuffer: MTLBuffer?
    private var trailBuffer: MTLBuffer?
    private var particlePos: [Float] = []    // xyz per particle
    private var particlePrev: [Float] = []   // previous frame, for trails
    private var particleAge: [Double] = []   // field-seconds since seeding
    private var particleStuck: [Double] = [] // real seconds in near-zero flow
    private var particlesSeeded = false
    private var lastDrawTime: Double = 0
    private var sliceTexture: MTLTexture?
    private var sliceTextureVersion: Int = -1

    private var vertexBuffer: MTLBuffer?
    private var indexBuffer: MTLBuffer?
    private var indexCount: Int = 0
    private var lineBuffer: MTLBuffer?
    private var lineVertexCount: Int = 0
    private var builtGeometryVersion: Int = -1
    private var builtColorVersion: Int = -1
    private var builtLineVersion: Int = -1
    private var builtWireframe: Bool = false
    private var builtLineSignature: String = ""

    init(state: AppState) { self.state = state }

    private func setup(_ view: MTKView) {
        guard device == nil, let dev = view.device else { return }
        device = dev
        queue = dev.makeCommandQueue()
        guard let lib = dev.makeDefaultLibrary() else { return }

        let meshDesc = MTLRenderPipelineDescriptor()
        meshDesc.vertexFunction = lib.makeFunction(name: "mesh_vertex")
        meshDesc.fragmentFunction = lib.makeFunction(name: "mesh_fragment")
        meshDesc.colorAttachments[0].pixelFormat = view.colorPixelFormat
        meshDesc.depthAttachmentPixelFormat = view.depthStencilPixelFormat
        meshPipeline = try? dev.makeRenderPipelineState(descriptor: meshDesc)

        let lineDesc = MTLRenderPipelineDescriptor()
        lineDesc.vertexFunction = lib.makeFunction(name: "line_vertex")
        lineDesc.fragmentFunction = lib.makeFunction(name: "line_fragment")
        lineDesc.colorAttachments[0].pixelFormat = view.colorPixelFormat
        lineDesc.depthAttachmentPixelFormat = view.depthStencilPixelFormat
        linePipeline = try? dev.makeRenderPipelineState(descriptor: lineDesc)

        let ds = MTLDepthStencilDescriptor()
        ds.depthCompareFunction = .less
        ds.isDepthWriteEnabled = true
        depthState = dev.makeDepthStencilState(descriptor: ds)

        // Live CFD pipelines: alpha-blended, depth-tested, no depth write
        // so particles/slice composite over the mesh without occluding
        // each other.
        func blendedPipeline(vertex: String, fragment: String) -> MTLRenderPipelineState? {
            let desc = MTLRenderPipelineDescriptor()
            desc.vertexFunction = lib.makeFunction(name: vertex)
            desc.fragmentFunction = lib.makeFunction(name: fragment)
            desc.colorAttachments[0].pixelFormat = view.colorPixelFormat
            desc.colorAttachments[0].isBlendingEnabled = true
            desc.colorAttachments[0].rgbBlendOperation = .add
            desc.colorAttachments[0].sourceRGBBlendFactor = .sourceAlpha
            desc.colorAttachments[0].destinationRGBBlendFactor = .oneMinusSourceAlpha
            desc.colorAttachments[0].alphaBlendOperation = .add
            desc.colorAttachments[0].sourceAlphaBlendFactor = .one
            desc.colorAttachments[0].destinationAlphaBlendFactor = .oneMinusSourceAlpha
            desc.depthAttachmentPixelFormat = view.depthStencilPixelFormat
            return try? dev.makeRenderPipelineState(descriptor: desc)
        }
        particlePipeline = blendedPipeline(vertex: "particle_vertex",
                                           fragment: "particle_fragment")
        slicePipeline = blendedPipeline(vertex: "slice_vertex",
                                        fragment: "slice_fragment")
        let bds = MTLDepthStencilDescriptor()
        bds.depthCompareFunction = .less
        bds.isDepthWriteEnabled = false
        blendDepthState = dev.makeDepthStencilState(descriptor: bds)

        // Preallocated particle/trail buffers (position+colour per vertex;
        // trails are one segment per particle).
        particleBuffer = dev.makeBuffer(
            length: maxParticles * 6 * MemoryLayout<Float>.size,
            options: .storageModeShared)
        trailBuffer = dev.makeBuffer(
            length: maxParticles * 12 * MemoryLayout<Float>.size,
            options: .storageModeShared)
    }

    // Interleaved: position(3) normal(3) color(3)
    private func rebuildMesh() {
        guard let dev = device else { return }
        let pos = state.positions
        let idx = state.indices
        let vc = pos.count / 3
        guard vc > 0, !idx.isEmpty else {
            vertexBuffer = nil; indexBuffer = nil; indexCount = 0
            return
        }
        var normals = [Float](repeating: 0, count: vc * 3)
        let tc = idx.count / 3
        for t in 0..<tc {
            let a = Int(idx[t * 3]), b = Int(idx[t * 3 + 1]), c = Int(idx[t * 3 + 2])
            guard a < vc, b < vc, c < vc else { continue }
            let pa = SIMD3<Float>(pos[a * 3], pos[a * 3 + 1], pos[a * 3 + 2])
            let pb = SIMD3<Float>(pos[b * 3], pos[b * 3 + 1], pos[b * 3 + 2])
            let pc = SIMD3<Float>(pos[c * 3], pos[c * 3 + 1], pos[c * 3 + 2])
            let n = simd_cross(pb - pa, pc - pa)
            for v in [a, b, c] {
                normals[v * 3] += n.x; normals[v * 3 + 1] += n.y; normals[v * 3 + 2] += n.z
            }
        }
        let colors = state.vertexColors
        var verts = [Float]()
        verts.reserveCapacity(vc * 9)
        for i in 0..<vc {
            verts.append(pos[i * 3]); verts.append(pos[i * 3 + 1]); verts.append(pos[i * 3 + 2])
            var n = SIMD3<Float>(normals[i * 3], normals[i * 3 + 1], normals[i * 3 + 2])
            let l = simd_length(n)
            n = l > 1e-12 ? n / l : SIMD3<Float>(0, 0, 1)
            verts.append(n.x); verts.append(n.y); verts.append(n.z)
            if i * 3 + 2 < colors.count {
                verts.append(colors[i * 3]); verts.append(colors[i * 3 + 1]); verts.append(colors[i * 3 + 2])
            } else {
                verts.append(0.6); verts.append(0.7); verts.append(0.85)
            }
        }
        vertexBuffer = dev.makeBuffer(bytes: verts,
                                      length: verts.count * MemoryLayout<Float>.size,
                                      options: .storageModeShared)
        indexBuffer = dev.makeBuffer(bytes: idx,
                                     length: idx.count * MemoryLayout<UInt32>.size,
                                     options: .storageModeShared)
        indexCount = idx.count
    }

    // Line segments: position(3) color(3) per vertex.
    private func rebuildLines() {
        guard let dev = device else { return }
        var segs: [Float] = []
        func seg(_ a: Vec3, _ b: Vec3, _ c: (Float, Float, Float)) {
            segs += [Float(a.x), Float(a.y), Float(a.z), c.0, c.1, c.2]
            segs += [Float(b.x), Float(b.y), Float(b.z), c.0, c.1, c.2]
        }
        func arrow(from: Vec3, dir: Vec3, length: Double, color: (Float, Float, Float)) {
            let d = dir.unit
            guard d.length > 0, length > 0 else { return }
            let tip = from + d * length
            seg(from, tip, color)
            // Arrowhead: two barbs in a plane containing the direction.
            var side = d.cross(Vec3(x: 0, y: 0, z: 1))
            if side.length < 1e-6 { side = d.cross(Vec3(x: 0, y: 1, z: 0)) }
            side = side.unit
            let back = tip - d * (length * 0.22)
            seg(tip, back + side * (length * 0.10), color)
            seg(tip, back - side * (length * 0.10), color)
            let side2 = d.cross(side).unit
            seg(tip, back + side2 * (length * 0.10), color)
            seg(tip, back - side2 * (length * 0.10), color)
        }

        let stats = state.stats
        let extent = max((stats?.maxDimension ?? 1.0) * max(state.placement.scale, 0.001), 0.1)
        // Mesh-space point -> world (placement applied), matching the
        // mesh model matrix. Arrows/streamlines must live in world too.
        func toWorld(_ p: Vec3) -> Vec3 {
            state.placement.position +
                placementRotate(p, rotationDeg: state.placement.rotationDeg, inverse: false) *
                state.placement.scale
        }
        func dirToWorld(_ v: Vec3) -> Vec3 {
            placementRotate(v, rotationDeg: state.placement.rotationDeg, inverse: false)
        }
        let centroid = state.worldCentroid

        // Axes at the origin: X aft (red), Y up (green),
        // Z starboard/span (blue).
        let ax = extent * 0.7
        arrow(from: state.placement.position, dir: dirToWorld(Vec3(x: 1, y: 0, z: 0)), length: ax, color: (1, 0.25, 0.25))
        arrow(from: state.placement.position, dir: dirToWorld(Vec3(x: 0, y: 1, z: 0)), length: ax, color: (0.3, 1, 0.35))
        arrow(from: state.placement.position, dir: dirToWorld(Vec3(x: 0, y: 0, z: 1)), length: ax, color: (0.35, 0.55, 1))

        // Global wind arrow upstream of the model.
        let wind = dirToWorld(state.wind)  // state.wind is body-frame
        if wind.length > 0 {
            let start = centroid - wind.unit * (extent * 1.1) + Vec3(x: 0, y: extent * 0.55, z: 0)
            arrow(from: start, dir: wind, length: extent * 0.8, color: (0.2, 0.95, 1))
        }
        // Airflow sources.
        for src in state.sources {
            let len = extent * 0.45
            arrow(from: src.center - src.direction * (len * 0.5),
                  dir: src.direction, length: len, color: (1, 0.75, 0.2))
            if src.radius > 0 {
                // Radius ring in the plane normal to the direction.
                var u = src.direction.cross(Vec3(x: 0, y: 0, z: 1))
                if u.length < 1e-6 { u = src.direction.cross(Vec3(x: 0, y: 1, z: 0)) }
                u = u.unit
                let v = src.direction.cross(u).unit
                var prev: Vec3? = nil
                for i in 0...24 {
                    let t = Double(i) / 24.0 * 2 * Double.pi
                    let p = src.center + u * (cos(t) * src.radius) + v * (sin(t) * src.radius)
                    if let prev = prev { seg(prev, p, (1, 0.75, 0.2)) }
                    prev = p
                }
            }
        }
        // Force vectors: aerodynamic (magenta), gravity (white), point
        // forces (orange), resultant (yellow). Scaled to the largest.
        var vectors: [(Vec3, Vec3, (Float, Float, Float))] = []
        if let r = state.results {
            // Aero force is body-frame; grey it out when stale.
            let c: (Float, Float, Float) = state.resultsStale
                ? (0.45, 0.45, 0.45) : (1, 0.3, 0.95)
            vectors.append((centroid, dirToWorld(r.force), c))
        }
        if state.gravityOn {
            vectors.append((centroid, state.gravityForce, (1, 1, 1)))
        }
        for pf in state.pointForces {
            vectors.append((pf.position, pf.force, (1, 0.55, 0.15)))
        }
        vectors.append((centroid, state.resultantForce, (1, 0.95, 0.2)))
        let maxForce = vectors.map { $0.1.length }.max() ?? 0
        if maxForce > 1e-9 {
            for (origin, f, color) in vectors where f.length > 1e-9 {
                arrow(from: origin, dir: f,
                      length: extent * 0.85 * f.length / maxForce, color: color)
            }
        }

        // Streamlines through the LBM field.
        if state.showStreamlines && state.hasField && !state.resultsStale
            && !state.liveActive && !state.liveFinal {
            for line in state.streamlines() {
                for i in 1..<line.count {
                    let speed = state.sampleField(at: line[i])?.velocity.length
                        ?? state.environment.speed
                    let t = state.environment.speed > 0
                        ? speed / (state.environment.speed * 1.6) : 0.5
                    let c = colorMap(t)
                    seg(toWorld(line[i - 1]), toWorld(line[i]), (Float(c.0), Float(c.1), Float(c.2)))
                }
            }
        }

        lineVertexCount = segs.count / 6
        lineBuffer = segs.isEmpty ? nil
            : dev.makeBuffer(bytes: segs,
                             length: segs.count * MemoryLayout<Float>.size,
                             options: .storageModeShared)
    }

    /// Cheap fingerprint of everything the line geometry depends on, so
    /// edits in any panel refresh arrows/vectors without manual plumbing.
    private func lineSignature() -> String {
        var parts: [String] = []
        let w = state.wind
        parts.append("\(w.x),\(w.y),\(w.z)")
        parts.append(state.showStreamlines ? "sl1" : "sl0")
        parts.append(state.hasField ? "f1" : "f0")
        parts.append(state.liveActive ? "live1" : "live0")
        parts.append(state.liveFinal ? "fin1" : "fin0")
        parts.append(state.resultsStale ? "stale1" : "stale0")
        parts.append("\(state.placement.position.x),\(state.placement.position.y),\(state.placement.position.z),\(state.placement.rotationDeg.x),\(state.placement.rotationDeg.y),\(state.placement.rotationDeg.z),\(state.placement.scale)")
        parts.append("\(state.environment.speed)")
        parts.append(state.gravityOn ? "g1" : "g0")
        parts.append("\(state.massKg)")
        for s in state.sources {
            parts.append("\(s.azimuthDeg),\(s.elevationDeg),\(s.speed),\(s.radius),\(s.center.x),\(s.center.y),\(s.center.z)")
        }
        for pf in state.pointForces {
            parts.append("\(pf.force.x),\(pf.force.y),\(pf.force.z),\(pf.position.x),\(pf.position.y),\(pf.position.z)")
        }
        if let r = state.results {
            parts.append("\(r.force.x),\(r.force.y),\(r.force.z)")
        }
        if let s = state.stats {
            parts.append("\(s.centroid.x),\(s.centroid.y),\(s.centroid.z),\(s.maxDimension)")
        }
        return parts.joined(separator: ";")
    }

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        setup(view)
        guard let queue = queue,
              let drawable = view.currentDrawable,
              let pass = view.currentRenderPassDescriptor,
              let cmd = queue.makeCommandBuffer(),
              let enc = cmd.makeRenderCommandEncoder(descriptor: pass)
        else { return }

        if builtGeometryVersion != state.geometryVersion
            || builtColorVersion != state.colorVersion {
            rebuildMesh()
            builtGeometryVersion = state.geometryVersion
            builtColorVersion = state.colorVersion
        }
        let signature = lineSignature()
        if builtLineVersion != state.lineVersion || signature != builtLineSignature {
            rebuildLines()
            builtLineVersion = state.lineVersion
            builtLineSignature = signature
        }

        let cam = state.camera
        let dist = Float(cam.distance)
        // Eye offset in object axes: azimuth in the XZ plane from +X
        // (aft) toward +Z (starboard), elevation toward +Y (up).
        let eyeDir = cam.eyeDirection
        let eye = SIMD3<Float>(
            Float(cam.target.x) + dist * Float(eyeDir.x),
            Float(cam.target.y) + dist * Float(eyeDir.y),
            Float(cam.target.z) + dist * Float(eyeDir.z))
        let target = SIMD3<Float>(Float(cam.target.x), Float(cam.target.y), Float(cam.target.z))
        let aspect = Float(max(view.drawableSize.width, 1) / max(view.drawableSize.height, 1))
        let proj = matPerspective(fovyDeg: 45, aspect: aspect,
                                  near: max(dist / 100, 0.001), far: dist * 50 + 100)
        let upHint = cam.upHint
        let viewMat = matLookAt(eye: eye, center: target,
                                up: SIMD3<Float>(Float(upHint.x), Float(upHint.y), Float(upHint.z)))
        let placement = state.placement
        // Placement Euler XYZ: X roll, Y yaw, Z pitch (same rotation applied to wind/sources for solvers).
        let model = matTranslation(placement.position)
            * matRotationZ(placement.rotationDeg.z)
            * matRotationY(placement.rotationDeg.y)
            * matRotationX(placement.rotationDeg.x)
            * matScale(placement.scale)
        let mvp = proj * viewMat * model
        let lineMvp = proj * viewMat

        enc.setDepthStencilState(depthState)
        enc.setCullMode(.none)

        if let pipeline = meshPipeline, let vb = vertexBuffer, let ib = indexBuffer,
           indexCount > 0 {
            enc.setRenderPipelineState(pipeline)
            var uniforms = MeshUniforms(
                mvp: mvp, model: model,
                // Direction to the light: mostly above (+Y is up).
                lightDir: SIMD4<Float>(simd_normalize(SIMD3<Float>(0.4, 0.8, -0.5)), 0),
                overrideColor: SIMD4<Float>(0, 0, 0, 0))
            enc.setVertexBuffer(vb, offset: 0, index: 0)
            enc.setVertexBytes(&uniforms, length: MemoryLayout<MeshUniforms>.stride, index: 1)
            enc.setFragmentBytes(&uniforms, length: MemoryLayout<MeshUniforms>.stride, index: 1)
            enc.setTriangleFillMode(.fill)
            enc.drawIndexedPrimitives(type: .triangle, indexCount: indexCount,
                                      indexType: .uint32, indexBuffer: ib,
                                      indexBufferOffset: 0)
            if state.wireframe {
                uniforms.overrideColor = SIMD4<Float>(0.05, 0.05, 0.08, 1)
                enc.setVertexBytes(&uniforms, length: MemoryLayout<MeshUniforms>.stride, index: 1)
                enc.setFragmentBytes(&uniforms, length: MemoryLayout<MeshUniforms>.stride, index: 1)
                enc.setTriangleFillMode(.lines)
                enc.drawIndexedPrimitives(type: .triangle, indexCount: indexCount,
                                          indexType: .uint32, indexBuffer: ib,
                                          indexBufferOffset: 0)
                enc.setTriangleFillMode(.fill)
            }
        }

        drawLiveCFD(enc: enc, view: view, bodyMvp: mvp)

        if let pipeline = linePipeline, let lb = lineBuffer, lineVertexCount > 0 {
            enc.setRenderPipelineState(pipeline)
            var uniforms = LineUniforms(mvp: lineMvp)
            enc.setVertexBuffer(lb, offset: 0, index: 0)
            enc.setVertexBytes(&uniforms, length: MemoryLayout<LineUniforms>.stride, index: 1)
            enc.drawPrimitives(type: .line, vertexStart: 0, vertexCount: lineVertexCount)
        }

        enc.endEncoding()
        cmd.present(drawable)
        cmd.commit()
    }
}


// MARK: - Live CFD rendering (particles + slice, from solver snapshots)

extension Renderer {
    /// Draw the velocity slice plane and the advected particles for the
    /// latest snapshot. Called every frame; when paused, particles are
    /// NOT advected, aged or reseeded — the picture is exactly frozen.
    /// On the FINAL field the same advection continues through the final
    /// snapshot (steady field), which the UI labels FINAL.
    fileprivate func drawLiveCFD(enc: MTLRenderCommandEncoder, view: MTKView,
                                 bodyMvp: float4x4) {
        let now = Date().timeIntervalSinceReferenceDate
        let dtReal = lastDrawTime > 0 ? min(max(now - lastDrawTime, 0), 0.05) : 0
        lastDrawTime = now

        guard state.liveActive || state.liveFinal,
              let frame = state.liveStore.frame(), frame.hasField else {
            particlesSeeded = false
            return
        }

        // Slice plane first (translucent), particles over it.
        if state.liveSliceEnabled, let slice = frame.slice,
           let pipeline = slicePipeline {
            if slice.version != sliceTextureVersion, let dev = device,
               slice.width > 0, slice.height > 0,
               slice.bytes.count >= slice.width * slice.height * 4 {
                let desc = MTLTextureDescriptor.texture2DDescriptor(
                    pixelFormat: .rgba8Unorm, width: slice.width,
                    height: slice.height, mipmapped: false)
                desc.usage = .shaderRead
                desc.storageMode = .shared
                if let tex = dev.makeTexture(descriptor: desc) {
                    slice.bytes.withUnsafeBytes { raw in
                        if let base = raw.baseAddress {
                            tex.replace(
                                region: MTLRegionMake2D(0, 0, slice.width, slice.height),
                                mipmapLevel: 0, withBytes: base,
                                bytesPerRow: slice.width * 4)
                        }
                    }
                    sliceTexture = tex
                    sliceTextureVersion = slice.version
                }
            }
            if let tex = sliceTexture {
                let verts = sliceQuadVertices(frame: frame, slice: slice)
                enc.setDepthStencilState(blendDepthState)
                enc.setRenderPipelineState(pipeline)
                var uniforms = SliceUniforms(mvp: bodyMvp, opacity: 0.55,
                                             pad: SIMD3<Float>(0, 0, 0))
                verts.withUnsafeBytes { raw in
                    if let base = raw.baseAddress {
                        enc.setVertexBytes(base, length: raw.count, index: 0)
                    }
                }
                enc.setVertexBytes(&uniforms,
                                   length: MemoryLayout<SliceUniforms>.stride,
                                   index: 1)
                enc.setFragmentBytes(&uniforms,
                                     length: MemoryLayout<SliceUniforms>.stride,
                                     index: 1)
                enc.setFragmentTexture(tex, index: 0)
                enc.drawPrimitives(type: .triangle, vertexStart: 0,
                                   vertexCount: verts.count / 5)
            }
        }

        guard state.showLiveParticles else {
            enc.setDepthStencilState(depthState)
            return
        }
        let count = updateParticles(frame: frame, dtReal: dtReal)
        guard count > 0 else {
            enc.setDepthStencilState(depthState)
            return
        }

        // Short trails: previous position -> current position, dimmed.
        if let pipeline = linePipeline, let tb = trailBuffer {
            enc.setDepthStencilState(blendDepthState)
            enc.setRenderPipelineState(pipeline)
            var uniforms = LineUniforms(mvp: bodyMvp)
            enc.setVertexBuffer(tb, offset: 0, index: 0)
            enc.setVertexBytes(&uniforms,
                               length: MemoryLayout<LineUniforms>.stride,
                               index: 1)
            enc.drawPrimitives(type: .line, vertexStart: 0,
                               vertexCount: count * 2)
        }
        if let pipeline = particlePipeline, let pb = particleBuffer {
            enc.setDepthStencilState(blendDepthState)
            enc.setRenderPipelineState(pipeline)
            let pointSize = max(5, min(12, Float(view.drawableSize.height) / 160))
            var uniforms = ParticleUniforms(
                mvp: bodyMvp, pointSize: pointSize, alpha: 0.92,
                pad: SIMD2<Float>(0, 0))
            enc.setVertexBuffer(pb, offset: 0, index: 0)
            enc.setVertexBytes(&uniforms,
                               length: MemoryLayout<ParticleUniforms>.stride,
                               index: 1)
            enc.setFragmentBytes(&uniforms,
                                 length: MemoryLayout<ParticleUniforms>.stride,
                                 index: 1)
            enc.drawPrimitives(type: .point, vertexStart: 0,
                               vertexCount: count)
        }
        enc.setDepthStencilState(depthState)
    }

    /// Slice quad in body-frame metres (position xyz + uv per vertex).
    /// uv (0,0) is the top-left of the CPU-cut image: largest in-plane
    /// vertical, smallest in-plane horizontal (see rebuildLiveSlice).
    fileprivate func sliceQuadVertices(frame: LiveFieldStore.Frame,
                                       slice: LiveSliceImage) -> [Float] {
        let b = frame.box
        let pos = Float(min(max(slice.position, 0), 1))
        func lerp(_ lo: Double, _ hi: Double) -> Float {
            Float(lo) + pos * Float(hi - lo)
        }
        // Corners: top-left, top-right, bottom-left, bottom-right.
        let tl: (Float, Float, Float)
        let tr: (Float, Float, Float)
        let bl: (Float, Float, Float)
        let br: (Float, Float, Float)
        switch slice.axis {
        case .xy:
            let z = lerp(b[2], b[5])
            tl = (Float(b[0]), Float(b[4]), z)
            tr = (Float(b[3]), Float(b[4]), z)
            bl = (Float(b[0]), Float(b[1]), z)
            br = (Float(b[3]), Float(b[1]), z)
        case .xz:
            let y = lerp(b[1], b[4])
            tl = (Float(b[0]), y, Float(b[5]))
            tr = (Float(b[3]), y, Float(b[5]))
            bl = (Float(b[0]), y, Float(b[2]))
            br = (Float(b[3]), y, Float(b[2]))
        case .yz:
            let x = lerp(b[0], b[3])
            tl = (x, Float(b[4]), Float(b[2]))
            tr = (x, Float(b[4]), Float(b[5]))
            bl = (x, Float(b[1]), Float(b[2]))
            br = (x, Float(b[1]), Float(b[5]))
        }
        func v(_ c: (Float, Float, Float), _ u: Float, _ w: Float) -> [Float] {
            [c.0, c.1, c.2, u, w]
        }
        return v(tl, 0, 0) + v(tr, 1, 0) + v(bl, 0, 1)
            + v(bl, 0, 1) + v(tr, 1, 0) + v(br, 1, 1)
    }

    /// Nearest-cell speed magnitude from the snapshot field (m/s).
    fileprivate func snapshotSpeed(frame: LiveFieldStore.Frame,
                                   x: Float, y: Float, z: Float) -> Double {
        let (nx, ny, nz) = frame.dims
        let b = frame.box
        func index(_ value: Float, _ lo: Double, _ hi: Double, _ n: Int) -> Int {
            guard hi > lo else { return 0 }
            let f = (Double(value) - lo) / (hi - lo) * Double(n - 1)
            return min(max(Int(f.rounded()), 0), n - 1)
        }
        let ix = index(x, b[0], b[3], nx)
        let iy = index(y, b[1], b[4], ny)
        let iz = index(z, b[2], b[5], nz)
        let idx = ((iz * ny + iy) * nx + ix) * 4
        guard idx + 2 < frame.field.count else { return 0 }
        let a = Double(frame.field[idx])
        let c = Double(frame.field[idx + 1])
        let d = Double(frame.field[idx + 2])
        return (a * a + c * c + d * d).squareRoot()
    }

    /// Random point in the domain box. Upstream seeds sit on a plane
    /// facing the effective wind near the inflow side of the box;
    /// initial seeds are distributed through the volume so the flow is
    /// visible immediately instead of filling in from one plane.
    fileprivate func seedPoint(frame: LiveFieldStore.Frame,
                               upstream: Bool) -> Vec3 {
        let b = frame.box
        let center = Vec3(x: (b[0] + b[3]) / 2, y: (b[1] + b[4]) / 2,
                          z: (b[2] + b[5]) / 2)
        let windDir = frame.windDir.length > 1e-9
            ? frame.windDir.unit : Vec3(x: 1, y: 0, z: 0)
        var u = windDir.cross(Vec3(x: 0, y: 0, z: 1))
        if u.length < 1e-6 { u = windDir.cross(Vec3(x: 0, y: 1, z: 0)) }
        u = u.unit
        let v = windDir.cross(u).unit
        var loW = Double.greatestFiniteMagnitude, hiW = -Double.greatestFiniteMagnitude
        var loU = Double.greatestFiniteMagnitude, hiU = -Double.greatestFiniteMagnitude
        var loV = Double.greatestFiniteMagnitude, hiV = -Double.greatestFiniteMagnitude
        for cx in [b[0], b[3]] {
            for cy in [b[1], b[4]] {
                for cz in [b[2], b[5]] {
                    let corner = Vec3(x: cx, y: cy, z: cz)
                    loW = min(loW, corner.dot(windDir)); hiW = max(hiW, corner.dot(windDir))
                    loU = min(loU, corner.dot(u)); hiU = max(hiU, corner.dot(u))
                    loV = min(loV, corner.dot(v)); hiV = max(hiV, corner.dot(v))
                }
            }
        }
        func rand(_ lo: Double, _ hi: Double) -> Double {
            lo + Double.random(in: 0...1) * (hi - lo)
        }
        for _ in 0..<8 {
            let along = upstream
                ? rand(loW + 0.02 * (hiW - loW), loW + 0.05 * (hiW - loW))
                : rand(loW, hiW)
            let pu = rand(loU + 0.02 * (hiU - loU), hiU - 0.02 * (hiU - loU))
            let pv = rand(loV + 0.02 * (hiV - loV), hiV - 0.02 * (hiV - loV))
            let p = center
                + windDir * (along - center.dot(windDir))
                + u * (pu - center.dot(u))
                + v * (pv - center.dot(v))
            if p.x >= b[0], p.x <= b[3], p.y >= b[1], p.y <= b[4],
               p.z >= b[2], p.z <= b[5] {
                return p
            }
        }
        // Fallback: clamp the centre-plane point into the box.
        let along = upstream ? loW + 0.03 * (hiW - loW) : center.dot(windDir)
        var p = center + windDir * (along - center.dot(windDir))
        p.x = min(max(p.x, b[0]), b[3])
        p.y = min(max(p.y, b[1]), b[4])
        p.z = min(max(p.z, b[2]), b[5])
        return p
    }

    fileprivate func reseed(frame: LiveFieldStore.Frame, index i: Int,
                            upstream: Bool) {
        let p = seedPoint(frame: frame, upstream: upstream)
        particlePos[i * 3] = Float(p.x)
        particlePos[i * 3 + 1] = Float(p.y)
        particlePos[i * 3 + 2] = Float(p.z)
        // No trail streak from the old position to the seed point.
        particlePrev[i * 3] = Float(p.x)
        particlePrev[i * 3 + 1] = Float(p.y)
        particlePrev[i * 3 + 2] = Float(p.z)
        particleAge[i] = 0
        particleStuck[i] = 0
    }

    /// Advect (unless paused), reseed, colour and upload particles.
    /// Returns the particle count drawn. Advection is aero_advect
    /// through the latest snapshot with dt = real frame time x the
    /// labelled display time scale; the field is real m/s.
    fileprivate func updateParticles(frame: LiveFieldStore.Frame,
                                     dtReal: Double) -> Int {
        let desired = min(max(Int(state.liveParticleCount.rounded()), 1),
                          maxParticles)
        if !particlesSeeded || particlePos.count != desired * 3 {
            particlePos = [Float](repeating: 0, count: desired * 3)
            particlePrev = [Float](repeating: 0, count: desired * 3)
            particleAge = [Double](repeating: 0, count: desired)
            particleStuck = [Double](repeating: 0, count: desired)
            for i in 0..<desired {
                reseed(frame: frame, index: i, upstream: false)
                // Stagger ages so reseeds do not happen in lockstep.
                particleAge[i] = Double.random(in: 0...1)
            }
            particlesSeeded = true
        }

        if !frame.paused {
            particlePrev = particlePos
            let dtDisplay = dtReal * state.liveTimeScale
            if dtDisplay > 0 {
                Core.advect(field: frame.field, dims: frame.dims,
                            box: frame.box, particles: &particlePos,
                            dt: dtDisplay)
            }
            let b = frame.box
            let diag = ((b[3] - b[0]) * (b[3] - b[0])
                + (b[4] - b[1]) * (b[4] - b[1])
                + (b[5] - b[2]) * (b[5] - b[2])).squareRoot()
            let maxAge = min(max(diag / max(frame.windSpeed, 0.5) * 3, 0.5), 30)
            for i in 0..<desired {
                particleAge[i] += dtDisplay
                let x = particlePos[i * 3]
                let y = particlePos[i * 3 + 1]
                let z = particlePos[i * 3 + 2]
                let outside = Double(x) < b[0] || Double(x) > b[3]
                    || Double(y) < b[1] || Double(y) > b[4]
                    || Double(z) < b[2] || Double(z) > b[5]
                if outside || particleAge[i] > maxAge {
                    reseed(frame: frame, index: i, upstream: true)
                    continue
                }
                // Stuck in solid / stagnation: near-zero snapshot speed
                // for a sustained real-time interval. Only once the
                // solver has published a real field (maxVelocity > 0),
                // so the initial zero snapshot causes no churn.
                if frame.maxVelocity > 0.1 {
                    let speed = snapshotSpeed(frame: frame, x: x, y: y, z: z)
                    if speed < max(0.02, 0.002 * frame.maxVelocity) {
                        particleStuck[i] += dtReal
                        if particleStuck[i] > 2.0 {
                            reseed(frame: frame, index: i, upstream: true)
                        }
                    } else {
                        particleStuck[i] = 0
                    }
                }
            }
        } else {
            // Paused: trails collapse onto the frozen positions.
            particlePrev = particlePos
        }

        // Colour by local snapshot speed, legend 0...maxVelocity m/s.
        var pointVerts = [Float]()
        pointVerts.reserveCapacity(desired * 6)
        var trailVerts = [Float]()
        trailVerts.reserveCapacity(desired * 12)
        let scale = frame.maxVelocity > 1e-9 ? frame.maxVelocity : 1
        for i in 0..<desired {
            let x = particlePos[i * 3]
            let y = particlePos[i * 3 + 1]
            let z = particlePos[i * 3 + 2]
            let speed = snapshotSpeed(frame: frame, x: x, y: y, z: z)
            let c = colorMap(speed / scale)
            pointVerts += [x, y, z, Float(c.0), Float(c.1), Float(c.2)]
            trailVerts += [particlePrev[i * 3], particlePrev[i * 3 + 1],
                           particlePrev[i * 3 + 2],
                           Float(c.0 * 0.55), Float(c.1 * 0.55),
                           Float(c.2 * 0.55)]
            trailVerts += [x, y, z, Float(c.0), Float(c.1), Float(c.2)]
        }
        if let pb = particleBuffer {
            pointVerts.withUnsafeBytes { raw in
                if let base = raw.baseAddress {
                    pb.contents().copyMemory(from: base, byteCount: raw.count)
                }
            }
        }
        if let tb = trailBuffer {
            trailVerts.withUnsafeBytes { raw in
                if let base = raw.baseAddress {
                    tb.contents().copyMemory(from: base, byteCount: raw.count)
                }
            }
        }
        return desired
    }
}

// MARK: - Streamline advection (CPU, through the LBM field)

extension AppState {
    func streamlines() -> [[Vec3]] {
        guard hasField, let s = stats else { return [] }
        let windDir = wind.unit
        guard windDir.length > 0 else { return [] }
        // Seed plane upstream of the centroid, normal to the wind.
        var u = windDir.cross(Vec3(x: 0, y: 0, z: 1))
        if u.length < 1e-6 { u = windDir.cross(Vec3(x: 0, y: 1, z: 0)) }
        u = u.unit
        let v = windDir.cross(u).unit
        let extent = max(s.maxDimension, 0.1)
        let origin = s.centroid - windDir * (extent * 1.2)
        let span = extent * 0.9
        let step = extent / 60.0
        var lines: [[Vec3]] = []
        let seeds = 7
        for i in 0..<seeds {
            for j in 0..<seeds {
                let fu = seeds > 1 ? Double(i) / Double(seeds - 1) - 0.5 : 0
                let fv = seeds > 1 ? Double(j) / Double(seeds - 1) - 0.5 : 0
                var p = origin + u * (fu * span) + v * (fv * span)
                var line: [Vec3] = [p]
                for _ in 0..<240 {
                    guard let s1 = sampleField(at: p) else { break }
                    let vel = s1.velocity
                    if vel.length < 1e-6 { break }
                    // Midpoint (RK2) step with fixed arc length.
                    let mid = p + vel.unit * (step * 0.5)
                    let vel2 = sampleField(at: mid)?.velocity ?? vel
                    if vel2.length < 1e-6 { break }
                    p = p + vel2.unit * step
                    line.append(p)
                    if (p - s.centroid).length > extent * 2.2 { break }
                }
                if line.count > 2 { lines.append(line) }
            }
        }
        return lines
    }
}
