#!/usr/bin/env python3
"""Generate AeroLab.xcodeproj/project.pbxproj by scanning ios/AeroLab/.

Deterministic: object IDs are md5 hashes of (kind, path), file lists are
sorted. Run after adding/removing source files, and in CI after
ci_prepare.sh copies the shared C++ core into AeroLab/Core/.

Single app target, no external dependencies. Swift sources, Metal shaders
and core C/C++ sources go in the Sources phase; .xcassets go in Resources.
Headers, Info.plist and the bridging header are referenced but not built.
"""
import hashlib
import os
import sys

IOS_DIR = os.path.dirname(os.path.abspath(__file__))
APP_DIR = os.path.join(IOS_DIR, "AeroLab")
PROJ_DIR = os.path.join(IOS_DIR, "AeroLab.xcodeproj")

SOURCE_EXTS = {".swift", ".metal", ".cpp", ".cc", ".cxx", ".c", ".m", ".mm"}
HEADER_EXTS = {".h", ".hpp", ".hh"}
FILE_TYPES = {
    ".swift": "sourcecode.swift",
    ".metal": "sourcecode.metal",
    ".cpp": "sourcecode.cpp.cpp",
    ".cc": "sourcecode.cpp.cpp",
    ".cxx": "sourcecode.cpp.cpp",
    ".c": "sourcecode.c.c",
    ".m": "sourcecode.c.objc",
    ".mm": "sourcecode.cpp.objcpp",
    ".h": "sourcecode.c.h",
    ".hpp": "sourcecode.cpp.h",
    ".hh": "sourcecode.cpp.h",
    ".plist": "text.plist.xml",
    ".xcassets": "folder.assetcatalog",
    ".json": "text.json",
    ".md": "net.daringfireball.markdown",
}


def oid(kind, path):
    return hashlib.md5((kind + ":" + path).encode()).hexdigest()[:24].upper()


def q(s):
    """Quote a pbxproj string if it needs it."""
    if s and all(c.isalnum() or c in "_./-$" for c in s):
        return s
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'


def scan():
    """Return (dirs, files): relative paths under AeroLab/, sorted.

    dirs: every directory (excluding inside .xcassets).
    files: buildable/referenceable files plus .xcassets bundles.
    """
    dirs, files = [], []
    for root, dirnames, filenames in os.walk(APP_DIR):
        dirnames.sort()
        rel_root = os.path.relpath(root, APP_DIR)
        keep = []
        for d in dirnames:
            rel = d if rel_root == "." else rel_root + "/" + d
            if d.endswith(".xcassets"):
                files.append(rel)  # bundle: reference whole, do not descend
            else:
                dirs.append(rel)
                keep.append(d)
        dirnames[:] = keep
        for f in sorted(filenames):
            if f.startswith("."):
                continue
            rel = f if rel_root == "." else rel_root + "/" + f
            ext = os.path.splitext(f)[1].lower()
            if ext in SOURCE_EXTS or ext in HEADER_EXTS or ext in (".plist",):
                files.append(rel)
    return sorted(dirs), sorted(files)


def main():
    if not os.path.isdir(APP_DIR):
        sys.exit("error: %s not found" % APP_DIR)
    dirs, files = scan()
    sources = [f for f in files if os.path.splitext(f)[1].lower() in SOURCE_EXTS]
    resources = [f for f in files if f.endswith(".xcassets")]
    if not any(f.endswith(".swift") for f in sources):
        sys.exit("error: no Swift sources found under AeroLab/")
    core = [f for f in sources if f.startswith("Core/")]
    if not core:
        print("warning: no core sources in AeroLab/Core/ - run ci_prepare.sh "
              "first; the app will not link until the core is copied in.",
              file=sys.stderr)

    out = []
    w = out.append
    w("// !$*UTF8*$!")
    w("{")
    w("\tarchiveVersion = 1;")
    w("\tclasses = {")
    w("\t};")
    w("\tobjectVersion = 56;")
    w("\tobjects = {")
    w("")

    # PBXBuildFile
    w("/* Begin PBXBuildFile section */")
    for f in sources + resources:
        w("\t\t%s /* %s in %s */ = {isa = PBXBuildFile; fileRef = %s /* %s */; };"
          % (oid("build", f), os.path.basename(f),
             "Sources" if f in sources else "Resources",
             oid("file", f), os.path.basename(f)))
    w("/* End PBXBuildFile section */")
    w("")

    # PBXFileReference
    w("/* Begin PBXFileReference section */")
    w("\t\t%s /* AeroLab.app */ = {isa = PBXFileReference; explicitFileType = wrapper.application; includeInIndex = 0; path = AeroLab.app; sourceTree = BUILT_PRODUCTS_DIR; };"
      % oid("product", "AeroLab.app"))
    for f in files:
        ext = os.path.splitext(f)[1].lower()
        ftype = FILE_TYPES.get(ext, "text")
        w("\t\t%s /* %s */ = {isa = PBXFileReference; lastKnownFileType = %s; path = %s; sourceTree = \"<group>\"; };"
          % (oid("file", f), os.path.basename(f), ftype, q(os.path.basename(f))))
    w("/* End PBXFileReference section */")
    w("")

    # PBXGroup: root, Products, AeroLab, and one group per subdirectory.
    def children_of(dir_rel):
        """Group/file IDs directly inside dir_rel ('' = AeroLab/)."""
        ids = []
        for d in dirs:
            parent = os.path.dirname(d)
            if parent == dir_rel:
                ids.append((os.path.basename(d), oid("group", d)))
        for f in files:
            if os.path.dirname(f) == dir_rel:
                ids.append((os.path.basename(f), oid("file", f)))
        return [i for _, i in sorted(ids)]

    def group_block(gid, name, path, child_ids, source_tree='"<group>"'):
        w("\t\t%s /* %s */ = {" % (gid, name))
        w("\t\t\tisa = PBXGroup;")
        w("\t\t\tchildren = (")
        for c in child_ids:
            w("\t\t\t\t%s," % c)
        w("\t\t\t);")
        if path is not None:
            w("\t\t\tpath = %s;" % q(path))
        w("\t\t\tsourceTree = %s;" % source_tree)
        w("\t\t};")

    w("/* Begin PBXGroup section */")
    group_block(oid("group", ""), "root", None,
                [oid("group", "AeroLab"), oid("group", "Products")])
    group_block(oid("group", "Products"), "Products", None,
                [oid("product", "AeroLab.app")])
    group_block(oid("group", "AeroLab"), "AeroLab", "AeroLab", children_of(""))
    for d in dirs:
        group_block(oid("group", d), os.path.basename(d),
                    os.path.basename(d), children_of(d))
    w("/* End PBXGroup section */")
    w("")

    # Build phases
    def phase(kind, name, build_files):
        w("\t\t%s /* %s */ = {" % (oid("phase", kind), name))
        w("\t\t\tisa = %s;" % kind)
        w("\t\t\tbuildActionMask = 2147483647;")
        w("\t\t\tfiles = (")
        for f in build_files:
            w("\t\t\t\t%s /* %s in %s */,"
              % (oid("build", f), os.path.basename(f), name))
        w("\t\t\t);")
        w("\t\t\trunOnlyForDeploymentPostprocessing = 0;")
        w("\t\t};")

    w("/* Begin PBXFrameworksBuildPhase section */")
    phase("PBXFrameworksBuildPhase", "Frameworks", [])
    w("/* End PBXFrameworksBuildPhase section */")
    w("")
    w("/* Begin PBXResourcesBuildPhase section */")
    phase("PBXResourcesBuildPhase", "Resources", resources)
    w("/* End PBXResourcesBuildPhase section */")
    w("")
    w("/* Begin PBXSourcesBuildPhase section */")
    phase("PBXSourcesBuildPhase", "Sources", sources)
    w("/* End PBXSourcesBuildPhase section */")
    w("")

    # Native target
    w("/* Begin PBXNativeTarget section */")
    w("\t\t%s /* AeroLab */ = {" % oid("target", "AeroLab"))
    w("\t\t\tisa = PBXNativeTarget;")
    w("\t\t\tbuildConfigurationList = %s /* Build configuration list for PBXNativeTarget \"AeroLab\" */;"
      % oid("configlist", "target"))
    w("\t\t\tbuildPhases = (")
    for kind, name in (("PBXSourcesBuildPhase", "Sources"),
                       ("PBXFrameworksBuildPhase", "Frameworks"),
                       ("PBXResourcesBuildPhase", "Resources")):
        w("\t\t\t\t%s /* %s */," % (oid("phase", kind), name))
    w("\t\t\t);")
    w("\t\t\tbuildRules = (")
    w("\t\t\t);")
    w("\t\t\tdependencies = (")
    w("\t\t\t);")
    w("\t\t\tname = AeroLab;")
    w("\t\t\tproductName = AeroLab;")
    w("\t\t\tproductReference = %s /* AeroLab.app */;" % oid("product", "AeroLab.app"))
    w("\t\t\tproductType = \"com.apple.product-type.application\";")
    w("\t\t};")
    w("/* End PBXNativeTarget section */")
    w("")

    # Project
    w("/* Begin PBXProject section */")
    w("\t\t%s /* Project object */ = {" % oid("project", "AeroLab"))
    w("\t\t\tisa = PBXProject;")
    w("\t\t\tattributes = {")
    w("\t\t\t\tBuildIndependentTargetsInParallel = 1;")
    w("\t\t\t\tLastSwiftUpdateCheck = 1500;")
    w("\t\t\t\tLastUpgradeCheck = 1500;")
    w("\t\t\t\tTargetAttributes = {")
    w("\t\t\t\t\t%s = {" % oid("target", "AeroLab"))
    w("\t\t\t\t\t\tCreatedOnToolsVersion = 15.0;")
    w("\t\t\t\t\t};")
    w("\t\t\t\t};")
    w("\t\t\t};")
    w("\t\t\tbuildConfigurationList = %s /* Build configuration list for PBXProject \"AeroLab\" */;"
      % oid("configlist", "project"))
    w("\t\t\tcompatibilityVersion = \"Xcode 14.0\";")
    w("\t\t\tdevelopmentRegion = en;")
    w("\t\t\thasScannedForEncodings = 0;")
    w("\t\t\tknownRegions = (")
    w("\t\t\t\ten,")
    w("\t\t\t\tBase,")
    w("\t\t\t);")
    w("\t\t\tmainGroup = %s;" % oid("group", ""))
    w("\t\t\tproductRefGroup = %s /* Products */;" % oid("group", "Products"))
    w("\t\t\tprojectDirPath = \"\";")
    w("\t\t\tprojectRoot = \"\";")
    w("\t\t\ttargets = (")
    w("\t\t\t\t%s /* AeroLab */," % oid("target", "AeroLab"))
    w("\t\t\t);")
    w("\t\t};")
    w("/* End PBXProject section */")
    w("")

    # Build configurations
    def config(scope, name, settings):
        w("\t\t%s /* %s */ = {" % (oid("config", scope + name), name))
        w("\t\t\tisa = XCBuildConfiguration;")
        w("\t\t\tbuildSettings = {")
        for k, v in settings:
            w("\t\t\t\t%s = %s;" % (k, v))
        w("\t\t\t};")
        w("\t\t\tname = %s;" % name)
        w("\t\t};")

    project_common = [
        ("ALWAYS_SEARCH_USER_PATHS", "NO"),
        ("CLANG_CXX_LANGUAGE_STANDARD", '"c++17"'),
        ("CLANG_CXX_LIBRARY", '"libc++"'),
        ("CLANG_ENABLE_MODULES", "YES"),
        ("CLANG_ENABLE_OBJC_ARC", "YES"),
        ("COPY_PHASE_STRIP", "NO"),
        ("DEBUG_INFORMATION_FORMAT", "dwarf"),
        ("ENABLE_STRICT_OBJC_MSGSEND", "YES"),
        ("GCC_C_LANGUAGE_STANDARD", "gnu17"),
        ("IPHONEOS_DEPLOYMENT_TARGET", "17.0"),
        ("MTL_ENABLE_DEBUG_INFO", "NO"),
        ("MTL_FAST_MATH", "YES"),
        ("SDKROOT", "iphoneos"),
        ("SWIFT_VERSION", "5.0"),
    ]
    target_common = [
        ("ASSETCATALOG_COMPILER_APPICON_NAME", "AppIcon"),
        ("ASSETCATALOG_COMPILER_GLOBAL_ACCENT_COLOR_NAME", '""'),
        ("CLANG_CXX_LANGUAGE_STANDARD", '"c++17"'),
        ("CODE_SIGN_STYLE", "Automatic"),
        ("CURRENT_PROJECT_VERSION", "1"),
        ("DEVELOPMENT_TEAM", '""'),
        ("ENABLE_PREVIEWS", "NO"),
        ("GENERATE_INFOPLIST_FILE", "NO"),
        ("HEADER_SEARCH_PATHS", '"$(SRCROOT)/AeroLab/Core"'),
        ("INFOPLIST_FILE", "AeroLab/Info.plist"),
        ("IPHONEOS_DEPLOYMENT_TARGET", "17.0"),
        ("LD_RUNPATH_SEARCH_PATHS",
         '(\n\t\t\t\t\t"$(inherited)",\n\t\t\t\t\t"@executable_path/Frameworks",\n\t\t\t\t)'),
        ("MARKETING_VERSION", "1.0"),
        ("PRODUCT_BUNDLE_IDENTIFIER", "com.user.aerolab"),
        ("PRODUCT_NAME", '"$(TARGET_NAME)"'),
        ("SWIFT_OBJC_BRIDGING_HEADER", '"AeroLab/AeroLab-Bridging-Header.h"'),
        ("SWIFT_VERSION", "5.0"),
        ("TARGETED_DEVICE_FAMILY", '"1,2"'),
    ]
    w("/* Begin XCBuildConfiguration section */")
    config("project", "Debug", project_common + [
        ("DEBUG_INFORMATION_FORMAT", "dwarf"),
        ("ENABLE_TESTABILITY", "YES"),
        ("GCC_OPTIMIZATION_LEVEL", "0"),
        ("MTL_ENABLE_DEBUG_INFO", "INCLUDE_SOURCE"),
        ("ONLY_ACTIVE_ARCH", "YES"),
        ("SWIFT_ACTIVE_COMPILATION_CONDITIONS", "DEBUG"),
        ("SWIFT_OPTIMIZATION_LEVEL", '"-Onone"'),
    ])
    config("project", "Release", project_common + [
        ("DEBUG_INFORMATION_FORMAT", '"dwarf-with-dsym"'),
        ("ENABLE_NS_ASSERTIONS", "NO"),
        ("MTL_ENABLE_DEBUG_INFO", "NO"),
        ("SWIFT_COMPILATION_MODE", "wholemodule"),
        ("SWIFT_OPTIMIZATION_LEVEL", '"-O"'),
        ("VALIDATE_PRODUCT", "YES"),
    ])
    config("target", "Debug", target_common)
    config("target", "Release", target_common)
    w("/* End XCBuildConfiguration section */")
    w("")

    w("/* Begin XCConfigurationList section */")
    for scope, label in (("project", 'PBXProject "AeroLab"'),
                         ("target", 'PBXNativeTarget "AeroLab"')):
        w("\t\t%s /* Build configuration list for %s */ = {"
          % (oid("configlist", scope), label))
        w("\t\t\tisa = XCConfigurationList;")
        w("\t\t\tbuildConfigurations = (")
        w("\t\t\t\t%s /* Debug */," % oid("config", scope + "Debug"))
        w("\t\t\t\t%s /* Release */," % oid("config", scope + "Release"))
        w("\t\t\t);")
        w("\t\t\tdefaultConfigurationIsVisible = 0;")
        w("\t\t\tdefaultConfigurationName = Release;")
        w("\t\t};")
    w("/* End XCConfigurationList section */")
    w("\t};")
    w("\trootObject = %s /* Project object */;" % oid("project", "AeroLab"))
    w("}")
    w("")

    # Shared scheme so `xcodebuild -scheme AeroLab` works in CI without
    # relying on Xcode auto-creating user schemes.
    scheme_dir = os.path.join(PROJ_DIR, "xcshareddata", "xcschemes")
    os.makedirs(scheme_dir, exist_ok=True)
    scheme = """<?xml version="1.0" encoding="UTF-8"?>
<Scheme LastUpgradeVersion = "1500" version = "1.7">
   <BuildAction parallelizeBuildables = "YES" buildImplicitDependencies = "YES">
      <BuildActionEntries>
         <BuildActionEntry buildForTesting = "YES" buildForRunning = "YES" buildForProfiling = "YES" buildForArchiving = "YES" buildForAnalyzing = "YES">
            <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "%s" BuildableName = "AeroLab.app" BlueprintName = "AeroLab" ReferencedContainer = "container:AeroLab.xcodeproj">
            </BuildableReference>
         </BuildActionEntry>
      </BuildActionEntries>
   </BuildAction>
   <TestAction buildConfiguration = "Debug" selectedDebuggerIdentifier = "Xcode.DebuggerFoundation.Debugger.LLDB" selectedLauncherIdentifier = "Xcode.DebuggerFoundation.Launcher.LLDB" shouldUseLaunchSchemeArgsEnv = "YES">
      <MacroExpansion>
         <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "%s" BuildableName = "AeroLab.app" BlueprintName = "AeroLab" ReferencedContainer = "container:AeroLab.xcodeproj">
         </BuildableReference>
      </MacroExpansion>
      <Testables>
      </Testables>
   </TestAction>
   <LaunchAction buildConfiguration = "Debug" selectedDebuggerIdentifier = "Xcode.DebuggerFoundation.Debugger.LLDB" selectedLauncherIdentifier = "Xcode.DebuggerFoundation.Launcher.LLDB" launchStyle = "0" useCustomWorkingDirectory = "NO" ignoresPersistentStateOnLaunch = "NO" debugDocumentVersioning = "YES" debugServiceExtension = "internal" allowLocationSimulation = "YES">
      <BuildableProductRunnable runnableDebuggingMode = "0">
         <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "%s" BuildableName = "AeroLab.app" BlueprintName = "AeroLab" ReferencedContainer = "container:AeroLab.xcodeproj">
         </BuildableReference>
      </BuildableProductRunnable>
   </LaunchAction>
   <ProfileAction buildConfiguration = "Release" shouldUseLaunchSchemeArgsEnv = "YES" savedToolIdentifier = "" useCustomWorkingDirectory = "NO" debugDocumentVersioning = "YES">
      <BuildableProductRunnable runnableDebuggingMode = "0">
         <BuildableReference BuildableIdentifier = "primary" BlueprintIdentifier = "%s" BuildableName = "AeroLab.app" BlueprintName = "AeroLab" ReferencedContainer = "container:AeroLab.xcodeproj">
         </BuildableReference>
      </BuildableProductRunnable>
   </ProfileAction>
   <AnalyzeAction buildConfiguration = "Debug">
   </AnalyzeAction>
   <ArchiveAction buildConfiguration = "Release" revealArchiveInOrganizer = "YES">
   </ArchiveAction>
</Scheme>
""" % ((oid("target", "AeroLab"),) * 4)
    with open(os.path.join(scheme_dir, "AeroLab.xcscheme"), "w") as fh:
        fh.write(scheme)

    os.makedirs(PROJ_DIR, exist_ok=True)
    path = os.path.join(PROJ_DIR, "project.pbxproj")
    with open(path, "w") as fh:
        fh.write("\n".join(out))
    print("wrote %s (%d sources, %d resources, %d core files)"
          % (path, len(sources), len(resources), len(core)))


if __name__ == "__main__":
    main()
