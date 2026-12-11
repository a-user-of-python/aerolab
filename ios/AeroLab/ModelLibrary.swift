import Foundation

/// One model file in the Files-visible import folder.
struct ModelLibraryEntry: Identifiable, Equatable {
    let url: URL
    let sizeBytes: Int64
    let modified: Date?

    var id: String { url.path }
    var name: String { url.lastPathComponent }
    var format: String { url.pathExtension.lowercased() }
}

/// The model import folder: Documents/Models, visible in the Files app
/// under On My iPad > AeroLab > Models (UIFileSharingEnabled).
///
/// Foundation-only on purpose: the listing/filtering/migration logic is
/// compiled and unit-tested standalone in CI
/// (tools/model_library_test/main.swift).
enum ModelLibrary {
    static let folderName = "Models"
    /// v1.1 stored picker imports here, created only on first import and
    /// never listed anywhere. Migrated into Models and removed.
    static let legacyFolderName = "ImportedModels"
    static let supportedExtensions: Set<String> = ["stl", "obj", "ply", "3mf"]
    static let readmeName = "README.txt"
    static let readmeText = """
    AeroLab model import folder
    ===========================

    Drop 3D model files into this folder (Files app > On My iPad >
    AeroLab > Models), then open AeroLab and pick the file from the
    Model Library list in the Model panel.

    Supported formats: STL, OBJ, PLY, 3MF (units assumed to be metres).
    STEP is not supported - export a mesh from your CAD tool instead.

    Files you import with the in-app "Import from Files" button or via
    Open In / share sheet are also copied into this folder, so everything
    you have imported shows up in the same list.
    """

    static func folder(documents: URL) -> URL {
        documents.appendingPathComponent(folderName, isDirectory: true)
    }

    /// Create Documents/Models if needed (so the folder is visible in
    /// Files even before any import), migrate any v1.1 ImportedModels
    /// files into it, and drop a README.txt explaining the folder.
    /// Safe to call on every launch. Returns the folder URL.
    @discardableResult
    static func ensureFolder(documents: URL,
                             fileManager: FileManager = .default) -> URL {
        let dir = folder(documents: documents)
        try? fileManager.createDirectory(at: dir, withIntermediateDirectories: true)

        let legacy = documents.appendingPathComponent(legacyFolderName, isDirectory: true)
        if fileManager.fileExists(atPath: legacy.path) {
            let items = (try? fileManager.contentsOfDirectory(
                at: legacy, includingPropertiesForKeys: [.isDirectoryKey])) ?? []
            for item in items {
                let isDir = (try? item.resourceValues(forKeys: [.isDirectoryKey]))?
                    .isDirectory ?? false
                if isDir { continue }
                let dest = uniqueDestination(for: item.lastPathComponent,
                                             in: dir, fileManager: fileManager)
                try? fileManager.moveItem(at: item, to: dest)
            }
            // Remove the legacy folder only if it is now empty, so the
            // Files app shows one clear import folder, not two.
            let remaining = (try? fileManager.contentsOfDirectory(atPath: legacy.path)) ?? []
            if remaining.isEmpty {
                try? fileManager.removeItem(at: legacy)
            }
        }

        let readme = dir.appendingPathComponent(readmeName)
        if !fileManager.fileExists(atPath: readme.path) {
            try? readmeText.write(to: readme, atomically: true, encoding: .utf8)
        }
        return dir
    }

    /// Every supported model file directly in the folder, sorted by name.
    /// Unsupported files, subfolders and hidden files are skipped.
    static func entries(in dir: URL,
                        fileManager: FileManager = .default) -> [ModelLibraryEntry] {
        let keys: [URLResourceKey] = [.isDirectoryKey, .fileSizeKey, .contentModificationDateKey]
        let items = (try? fileManager.contentsOfDirectory(
            at: dir, includingPropertiesForKeys: keys)) ?? []
        var result: [ModelLibraryEntry] = []
        for item in items {
            if item.lastPathComponent.hasPrefix(".") { continue }
            guard supportedExtensions.contains(item.pathExtension.lowercased()) else { continue }
            let values = try? item.resourceValues(forKeys: Set(keys))
            if values?.isDirectory == true { continue }
            result.append(ModelLibraryEntry(
                url: item,
                sizeBytes: Int64(values?.fileSize ?? 0),
                modified: values?.contentModificationDate))
        }
        return result.sorted {
            $0.name.localizedCaseInsensitiveCompare($1.name) == .orderedAscending
        }
    }

    /// A destination in `dir` for `fileName` that does not overwrite an
    /// existing file ("wing.stl" -> "wing 2.stl" -> "wing 3.stl" ...).
    static func uniqueDestination(for fileName: String, in dir: URL,
                                  fileManager: FileManager = .default) -> URL {
        let candidate = dir.appendingPathComponent(fileName)
        if !fileManager.fileExists(atPath: candidate.path) { return candidate }
        let ext = candidate.pathExtension
        let base = ext.isEmpty ? fileName : String(fileName.dropLast(ext.count + 1))
        var n = 2
        while true {
            let name = ext.isEmpty ? "\(base) \(n)" : "\(base) \(n).\(ext)"
            let url = dir.appendingPathComponent(name)
            if !fileManager.fileExists(atPath: url.path) { return url }
            n += 1
        }
    }
}
