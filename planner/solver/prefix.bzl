"""@chair_solver: FATROP and BLASFEO as static libraries, built by chariot-third-party/build-solver.sh for the target's processor.

CHAIR_SOLVER=<the prefix it installed to> in the environment (--repo_env for a build) links them. Without it the planner is built with the stage
missing: it says so (Solver::ready()), and drives the candidate's way.
"""

def _prefix_impl(ctx):
    path = ctx.os.environ.get("CHAIR_SOLVER", "")
    if not path:
        ctx.file("BUILD.bazel", 'load("@rules_cc//cc:defs.bzl", "cc_library")\npackage(default_visibility = ["//visibility:public"])\ncc_library(name = "fatrop")\n')
        ctx.file("there.bzl", "THERE = False\n")
        return
    for lib in ["lib/libfatrop.a", "lib/libblasfeo.a"]:
        if not ctx.path(path).get_child(lib).exists:
            fail("CHAIR_SOLVER=%s has no %s: build it static, -DBUILD_SHARED_LIBS=OFF" % (path, lib))
    ctx.symlink(path + "/include", "include")
    ctx.symlink(path + "/lib", "lib")
    ctx.file("there.bzl", "THERE = True\n")
    ctx.file("BUILD.bazel", """
load("@rules_cc//cc:defs.bzl", "cc_import", "cc_library")
package(default_visibility = ["//visibility:public"])
cc_import(name = "blasfeo", static_library = "lib/libblasfeo.a")
cc_import(name = "fatrop_a", static_library = "lib/libfatrop.a", deps = [":blasfeo"])
cc_library(
    name = "fatrop",
    hdrs = glob(["include/**/*.h", "include/**/*.hpp"]),
    includes = ["include"],
    linkopts = ["-lm"],
    deps = [":fatrop_a"],
)
""")

_prefix = repository_rule(implementation = _prefix_impl, environ = ["CHAIR_SOLVER"])

def _ext_impl(_ctx):
    _prefix(name = "chair_solver")

solver = module_extension(implementation = _ext_impl)
