package com.example.rldog

import com.example.rldog.policy.PackageFiles
import com.example.rldog.policy.PolicyPackage
import java.io.File

/** The packages the app ships, straight from src/main/assets/policies/. Unit tests run from app/. */
object Fixtures {
    val policiesDir = File("src/main/assets/policies")

    fun files(dir: File) = PackageFiles { name -> File(dir, name).takeIf { it.isFile }?.readBytes() }

    val packages: List<PolicyPackage> by lazy {
        (policiesDir.listFiles { f -> f.isDirectory } ?: emptyArray()).sortedBy { it.name }.map { PolicyPackage(it.name, files(it)) }
    }

    val walk by lazy { PolicyPackage("walk", files(File(policiesDir, "walk"))) }

    val getup by lazy { PolicyPackage("walk_and_get_up", files(File(policiesDir, "walk_and_get_up"))) }

    val carpetGetup by lazy { PolicyPackage("carpet_walk_run_get_up", files(File(policiesDir, "carpet_walk_run_get_up"))) }

    /** The hardwood walk, run and get up (the same controllers as the carpet one; trained on the changed dog model). */
    val hardwoodGetup by lazy { PolicyPackage("hardwood_walk_run_get_up", files(File(policiesDir, "hardwood_walk_run_get_up"))) }

    /** The main policy: the straighter walk, run and get up (the same controllers). */
    val mainGetup by lazy { PolicyPackage("main_walk_run_get_up", files(File(policiesDir, "main_walk_run_get_up"))) }

    val balance by lazy { PolicyPackage("balance_v2", files(File(policiesDir, "balance_v2"))) }

    val walkAndRun by lazy { PolicyPackage("walk_and_run", files(File(policiesDir, "walk_and_run"))) }

    /** [dir]'s files, with walk_and_run/'s duck_controller.py (the file every new download carries) dropped in. */
    fun withNewController(dir: String) = PolicyPackage("$dir+new_controller") { name ->
        val from = if (name == "duck_controller.py") File(policiesDir, "walk_and_run") else File(policiesDir, dir)
        File(from, name).takeIf { it.isFile }?.readBytes()
    }

    val rubberFeetWalk by lazy { PolicyPackage("rubber_feet_walk", files(File(policiesDir, "rubber_feet_walk"))) }
}
