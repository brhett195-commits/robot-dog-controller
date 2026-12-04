package com.example.rldog.policy

import com.example.rldog.servo.ServoMap
import org.json.JSONObject
import java.security.MessageDigest

/** Reads one file of a package folder; null when the file isn't there. */
fun interface PackageFiles {
    fun read(name: String): ByteArray?
}

/** A Kotlin port of one duck_controller.py, chosen by that file's SHA-256. */
class ControllerPort(
    val name: String,
    val sha256: Set<String>,
    /** A port of balance_controller.py (chosen by that file's hash), not of duck_controller.py. */
    val balance: Boolean = false,
    /** A port of getup_controller.py (chosen by that file's hash). */
    val getup: Boolean = false,
    val create: (PolicyPackage, Policy) -> WalkController,
)

/**
 * Every duck_controller.py this app has a port of. A package whose duck_controller.py isn't byte-for-byte one of
 * these can't be run: port the new file (another WalkController), add it here with its SHA-256, and its golden
 * test says whether the port is right. `shasum -a 256 duck_controller.py` gives the hash.
 */
object ControllerPorts {
    val ALL = listOf(
        ControllerPort(
            name = "DuckController (duck_controller.py of session 1's walk)",
            sha256 = setOf("4167d2a7fbc29567fab5ba0c97d4c1b384d1759970fe4427d6e9d509b83fea35"),
        ) { pkg, policy -> DuckController(pkg.config!!, pkg.reference!!, policy) },
        ControllerPort(
            name = "RunController (duck_controller.py with walk to run)",
            sha256 = setOf("af93d7f7f67f53c319da2b0352e4770c492c4257b22a85a7209e412337d066f2"),
        ) { pkg, policy -> RunController(pkg.config!!, pkg.reference!!, policy) },
        ControllerPort(
            name = "BalanceController (balance_controller.py)",
            sha256 = setOf("a83672b5d0285e0e46985358c77cb4bafede12a39975dca22ba3b104032e3cd0"),
            balance = true,
        ) { pkg, policy -> BalanceController(pkg.config!!, pkg.reference!!, policy, pkg.liveLoadSign() ?: pkg.config.balance!!.loadSign) },
        ControllerPort(
            name = "GetupController (getup_controller.py: walk and get up, walk to run and get up)",
            sha256 = setOf(
                "51c6645d6cfc2fc62ddd780a8b2212fc574bb88a5fc293e1150f44578f1e0864", // walk_and_get_up (plain walk)
                "03e03193e3f15d992151fdcf429f496be380a8672e04f047044179b84c83499f", // carpet_walk_run_get_up (walk to run)
            ),
            getup = true,
        ) { pkg, policy -> GetupController(pkg.config!!, pkg.reference!!, pkg.getupConfig!!, pkg.walker!!, policy) },
    )

    fun forSha256(sha: String, balance: Boolean = false, getup: Boolean = false): ControllerPort? =
        ALL.firstOrNull { sha in it.sha256 && it.balance == balance && it.getup == getup }
}

/**
 * One folder under assets/policies/: policy.onnx, duck_controller.py, duck_config.json, reference.json,
 * duck_golden.json, servos.json (and the notes). Loading never throws: whatever is wrong is in [problems]
 * (it can't run at all) or [servoProblem] (it can't drive the servos).
 */
class PolicyPackage(val name: String, files: PackageFiles) {
    val problems = ArrayList<String>()
    /**
     * A folder with balance_controller.py is a balance package (walk + run + balance, recurrent, servo loads): its port
     * is chosen by balance_controller.py's hash, its config is robot_config.json, its golden balance_golden.json.
     * Folders without it go exactly the old way (duck_controller.py, duck_config.json, duck_golden.json).
     */
    val isBalance = files.read("balance_controller.py") != null
    /**
     * A folder with getup_controller.py is the walk-and-get-up package (a residual policy on a frozen walker + a scripted get-up):
     * its port is chosen by getup_controller.py's hash; it also carries getup_config.json and walker.json; its golden is
     * getup_golden.json (falls and get-ups recorded in the simulator).
     */
    val isGetup = !isBalance && files.read("getup_controller.py") != null
    private val controllerFile = if (isBalance) "balance_controller.py" else if (isGetup) "getup_controller.py" else "duck_controller.py"
    private val configFile = if (isBalance) "robot_config.json" else "duck_config.json"
    private val goldenFile = if (isBalance) "balance_golden.json" else if (isGetup) "getup_golden.json" else "duck_golden.json"
    /** The get-up package's own files (null otherwise). */
    val getupConfig: GetupConfig?
    val walker: WalkerNet?
    /** POLICY_NOTES.txt's first line: robot, task, training run, checkpoint. */
    val notes: String
    /** The page's name for it: TITLE.txt when the folder has one, else the folder name ("walk" -> "Walk"). */
    val title: String
    /** PAGE_NOTES.txt: what's different about this policy, shown on the page under its name (may be empty). */
    val pageNotes: String
    val controllerSha256: String
    val port: ControllerPort?
    val config: DuckConfig?
    val reference: Reference?
    val golden: String?
    val model: ByteArray?
    @Volatile var servoMap: ServoMap? = null
        private set
    @Volatile var servoProblem: String = ""
        private set
    /** servo_map.json: the model's joint angle -> the servo page's leg angle, for building servos.json in the app. */
    val servoFit: String?

    init {
        servoFit = files.read("servo_map.json")?.toString(Charsets.UTF_8)
        notes = files.read("POLICY_NOTES.txt")?.toString(Charsets.UTF_8)?.lineSequence()?.firstOrNull()?.trim().orEmpty()
        title = files.read("TITLE.txt")?.toString(Charsets.UTF_8)?.trim()?.takeIf { it.isNotEmpty() }
            ?: name.replace('_', ' ').replaceFirstChar { it.uppercase() }
        pageNotes = files.read("PAGE_NOTES.txt")?.toString(Charsets.UTF_8)?.trim().orEmpty()
        model = files.read("policy.onnx").also { if (it == null) problems += "policy.onnx is missing" }
        golden = files.read(goldenFile)?.toString(Charsets.UTF_8).also { if (it == null) problems += "$goldenFile is missing" }
        val controllerPy = files.read(controllerFile)
        controllerSha256 = controllerPy?.let { sha256(it) }.orEmpty()
        port = when {
            controllerPy == null -> {
                problems += "$controllerFile is missing"
                null
            }
            else -> ControllerPorts.forSha256(controllerSha256, isBalance, isGetup).also {
                if (it == null) {
                    problems += "this package's $controllerFile (sha256 ${controllerSha256.take(12)}…) isn't one this app has a " +
                        "Kotlin port of: port it and add it to ControllerPorts"
                }
            }
        }
        config = load(configFile, files) { DuckConfig.parse(it) }
        if (isBalance && config != null && config.balance == null) problems += "$configFile has no \"balance\" block"
        reference = load("reference.json", files) { Reference(JSONObject(it)) }
        getupConfig = if (isGetup) load("getup_config.json", files) { GetupConfig.parse(it) } else null
        walker = if (isGetup) load("walker.json", files) { WalkerNet(it) } else null

        var map: ServoMap? = null
        var why = ""
        val servos = files.read("servos.json")
        when {
            servos == null -> why = "servos.json is missing from policies/$name/. Make it with servo_sliders.py " +
                "(\"1. Go to the stand pose\" writes it into the package folder), copy it here and rebuild."
            config == null -> why = "servos.json can't be checked without duck_config.json"
            else -> try {
                map = ServoMap.parse(servos.toString(Charsets.UTF_8), config.joints)
            } catch (e: Exception) {
                why = e.message ?: e.toString()
            }
        }
        servoMap = map
        servoProblem = why
    }

    val runnable get() = problems.isEmpty()

    /** The balance policy's load signs on this dog: sign(k) of servos.json per joint (null without a servo map). */
    fun liveLoadSign(): DoubleArray? = servoMap?.joints?.map { if (it.k < 0) -1.0 else 1.0 }?.toDoubleArray()

    /** Joints where servos.json's sign(k) and robot_config.json's load_sign disagree about which way the servo turns. */
    fun loadSignMismatch(): List<String> {
        val live = liveLoadSign() ?: return emptyList()
        val cfg = config ?: return emptyList()
        val b = cfg.balance ?: return emptyList()
        return cfg.joints.indices.filter { live[it] != b.loadSign[it] }.map { cfg.joints[it] }
    }

    /** Use this mapping (made on the phone from the leg table) instead of servos.json. */
    fun useServoMap(map: ServoMap?, problem: String) {
        servoMap = map
        servoProblem = if (map == null) problem else ""
    }

    /** A fresh controller for this package's port, around [policy]. Only for a [runnable] package. */
    fun newController(policy: Policy): WalkController = port!!.create(this, policy)

    /**
     * The golden test with [policy]: the model's own sizes first ([modelInputs] / [modelOutputs], when known),
     * then the replay. This is what decides whether the legs may be powered with this package.
     */
    fun goldenTest(policy: Policy, modelInputs: Int? = null, modelOutputs: Int? = null, network: Policy = policy): GoldenResult {
        if (!runnable) return GoldenResult.failed(problems.joinToString("; "))
        val controller = try {
            newController(policy)
        } catch (e: Exception) {
            return GoldenResult.failed("the controller wouldn't start: ${e.message}")
        }
        if (modelInputs != null && modelInputs != controller.obsSize) {
            return GoldenResult.failed(
                "policy.onnx takes $modelInputs inputs, this package's controller builds ${controller.obsSize}: " +
                    "the controller in the package doesn't match this policy (fix the export)",
            )
        }
        if (modelOutputs != null && modelOutputs != controller.policyOutputs) {
            return GoldenResult.failed("policy.onnx gives $modelOutputs outputs, the controller expects ${controller.policyOutputs}")
        }
        return try {
            when {
                isBalance -> GoldenReplay.runBalance(golden!!, controller as BalanceController, network)
                isGetup -> GoldenReplay.runGetup(golden!!, controller as GetupController, network)
                else -> GoldenReplay.run(golden!!, controller)
            }
        } catch (e: Exception) {
            GoldenResult.failed("the replay stopped: $e")
        }
    }

    private fun <T> load(file: String, files: PackageFiles, parse: (String) -> T): T? {
        val bytes = files.read(file) ?: run {
            problems += "$file is missing"
            return null
        }
        return try {
            parse(bytes.toString(Charsets.UTF_8))
        } catch (e: Exception) {
            problems += "$file can't be read: ${e.message}"
            null
        }
    }

    companion object {
        fun sha256(bytes: ByteArray): String =
            MessageDigest.getInstance("SHA-256").digest(bytes).joinToString("") { "%02x".format(it) }
    }
}
