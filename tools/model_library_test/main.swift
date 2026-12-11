import Foundation

// Standalone test for ios/AeroLab/ModelLibrary.swift (Foundation-only).
// Run in CI: swiftc ios/AeroLab/ModelLibrary.swift tools/model_library_test/main.swift

var failures = 0
func check(_ condition: Bool, _ label: String) {
    if condition {
        print("PASS: \(label)")
    } else {
        print("FAIL: \(label)")
        failures += 1
    }
}

let fm = FileManager.default
let root = fm.temporaryDirectory
    .appendingPathComponent("aerolab-model-library-test-\(UUID().uuidString)")
let docs = root.appendingPathComponent("Documents", isDirectory: true)
try! fm.createDirectory(at: docs, withIntermediateDirectories: true)
defer { try? fm.removeItem(at: root) }

func write(_ text: String, to url: URL) {
    try! fm.createDirectory(at: url.deletingLastPathComponent(),
                            withIntermediateDirectories: true)
    try! text.write(to: url, atomically: true, encoding: .utf8)
}

// v1.1 state: picker imports sitting in ImportedModels, never listed.
let legacy = docs.appendingPathComponent("ImportedModels", isDirectory: true)
write("solid old", to: legacy.appendingPathComponent("old-wing.stl"))
write("not a model", to: legacy.appendingPathComponent("notes.txt"))

// First launch: folder must be created even though it starts empty of
// user files, legacy files migrate in, README appears.
let models = ModelLibrary.ensureFolder(documents: docs)
check(fm.fileExists(atPath: models.path), "Models folder created on ensure")
check(models.lastPathComponent == "Models", "folder is named Models")
check(fm.fileExists(atPath: models.appendingPathComponent("README.txt").path),
      "README.txt written into Models")
check(fm.fileExists(atPath: models.appendingPathComponent("old-wing.stl").path),
      "legacy ImportedModels file migrated into Models")
check(!fm.fileExists(atPath: legacy.path),
      "legacy ImportedModels folder removed after migration")

// User drops files in via the Files app, plus junk that must be ignored.
write("solid a", to: models.appendingPathComponent("Wing.STL"))
write("o part", to: models.appendingPathComponent("part.obj"))
write("ply", to: models.appendingPathComponent("scan.ply"))
write("3mf", to: models.appendingPathComponent("thing.3mf"))
write("png", to: models.appendingPathComponent("photo.png"))
write("hidden", to: models.appendingPathComponent(".hidden.stl"))
write("inner", to: models.appendingPathComponent("subdir/inner.stl"))

let entries = ModelLibrary.entries(in: models)
let names = entries.map(\.name)
check(names == ["old-wing.stl", "part.obj", "scan.ply", "thing.3mf", "Wing.STL"],
      "listing filters to STL/OBJ/PLY/3MF, skips hidden/subfolder/junk, sorted: \(names)")
check(entries.allSatisfy { $0.sizeBytes > 0 }, "entries carry file sizes")
check(entries.allSatisfy { $0.modified != nil }, "entries carry modification dates")
check(entries.first(where: { $0.name == "Wing.STL" })?.format == "stl",
      "uppercase extension recognised, format lowercased")

// ensureFolder is idempotent and does not clobber the README or files.
write("user edit", to: models.appendingPathComponent("README.txt"))
_ = ModelLibrary.ensureFolder(documents: docs)
let readme = try! String(contentsOf: models.appendingPathComponent("README.txt"),
                         encoding: .utf8)
check(readme == "user edit", "second ensure does not overwrite README")
check(ModelLibrary.entries(in: models).count == 5,
      "second ensure does not duplicate or drop models")

// Empty folder: exists, lists nothing (README is not a model).
let docs2 = root.appendingPathComponent("Documents2", isDirectory: true)
try! fm.createDirectory(at: docs2, withIntermediateDirectories: true)
let models2 = ModelLibrary.ensureFolder(documents: docs2)
check(fm.fileExists(atPath: models2.path), "empty Models folder still created")
check(ModelLibrary.entries(in: models2).isEmpty,
      "empty Models folder lists no models")

// Unique destination never overwrites.
let dest1 = ModelLibrary.uniqueDestination(for: "Wing.STL", in: models)
check(dest1.lastPathComponent == "Wing 2.STL",
      "uniqueDestination suffixes on collision: \(dest1.lastPathComponent)")
let dest2 = ModelLibrary.uniqueDestination(for: "fresh.obj", in: models)
check(dest2.lastPathComponent == "fresh.obj",
      "uniqueDestination passes through when free")

if failures > 0 {
    print("MODEL LIBRARY TESTS: \(failures) FAILURE(S)")
    exit(1)
}
print("MODEL LIBRARY TESTS: ALL PASS")
