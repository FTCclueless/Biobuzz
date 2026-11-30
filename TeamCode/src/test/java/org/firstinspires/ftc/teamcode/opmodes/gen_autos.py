"""Writes RedPlanned<Key>.java / BluePlanned<Key>.java from `AutoPlanner emit` output (argv[1]).

From the repo root, after a build that compiled the tests:
  java -cp <tests>:<main>:<deps> org.firstinspires.ftc.teamcode.opmodes.AutoPlanner emit > plan.txt
  python3 TeamCode/src/test/java/org/firstinspires/ftc/teamcode/opmodes/gen_autos.py plan.txt
"""
import os, re, sys

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../../../../../main/java/org/firstinspires/ftc/teamcode/opmodes/")
NAMES = {"ShootPark": "Preloads + Park", "Garden": "Garden", "Flower": "Flowers", "Spill": "Spill", "Max": "Max"}
DOCS = {
    "ShootPark": "Fire the preloads, park.",
    "Garden": "Fire the preloads, sweep our GARDEN's pollen, fire it, park.",
    "Flower": "Fire the preloads, take the pollen from the bottom of our FLOWERS, fire each load, park.",
    "Spill": "Fire the preloads, chase what the tipped HIVE spills (Limelight clusters), fire it, park.",
    "Max": "Every pickup the planner could fit: flowers, garden and spill, best order, park.",
}


def parse(path):
    plans, cur = {}, None
    for line in open(path):
        f = line.split()
        if not f:
            continue
        if f[0] == "PLAN":
            cur = {"steps": [], "points": int(f[3]), "time": float(f[4])}
            plans[(f[1], f[2])] = cur
        elif f[0] == "START":
            cur["start"] = xyh(f[1])
        elif f[0] in ("LEG", "PARKLEG"):
            # shortcut: straight legs only; a bend around the hive would need a compound path here.
            if f[1] != "-":
                sys.exit("leg with corners: teach gen_autos.py compound paths")
        elif f[0] == "SHOT":
            cur["steps"].append(("SHOT", xyh(f[1]), int(f[2]), float(f[4])))
        elif f[0] == "PICK":
            cur["steps"].append(("PICK", f[1], xyh(f[2]), xyh(f[3])))
        elif f[0] == "PARK":
            cur["park"] = None if f[1] == "none" else xyh(f[1])
    return plans


def xyh(s):
    return tuple(float(v) for v in s.split(","))


def rot(p, red):
    if red:
        return p
    h = p[2] + 180
    h = h - 360 if h > 180 else h
    return (-p[0] + 0.0, -p[1] + 0.0, h)


def P(p, red):
    x, y, h = rot(p, red)
    return "p(%.1f, %.1f, %.0f)" % (x, y, h)


def route_body(plan, red, park_name):
    lines, side_sign = [], 1 if red else -1
    shots = 0
    pending_spill = False
    for st in plan["steps"]:
        if st[0] == "PICK":
            kind, entry, exit_ = st[1], st[2], st[3]
            if kind == "GARDEN":
                lines.append("garden(%s, %s);" % (P(entry, red), P(exit_, red)))
            elif kind.startswith("FLOWER"):
                lines.append("flower(%s);%s" % (P(entry, red), "  // wall flower" if kind == "FLOWER_WALL" else "  // rear-wall flower"))
            else:
                pending_spill = True
                lines.append("if (spill(%s)) {  // nothing spilled / no Limelight: skip this load" % P(entry, red))
        else:
            _, pose, side, latest = st
            shots += 1
            ind = "    " if pending_spill else ""
            lines.append(ind + "driveTo(%s);" % P(pose, red))
            lines.append(ind + "if (!volley(%d, %.2f)) { park(%s); return; }  // volley %d: %s cell" % (
                side * side_sign, latest, park_name, shots,
                "+x (audience)" if side * side_sign > 0 else "-x (far)"))
            if pending_spill:
                lines.append("}")
                pending_spill = False
    lines.append("park(%s);" % park_name if plan["park"] else "// no time left to park")
    return "\n".join("        " + l for l in lines)


def placement(p, red):
    x, y, h = rot(p, red)
    return "centre (%.1f, %.1f), facing %.0f deg" % (x, y, h)


def gen(key, full, safe, red):
    color = "Red" if red else "Blue"
    cls = "%sPlanned%s" % (color, key)
    kinds = {s[1] for pl in (full, safe) for s in pl["steps"] if s[0] == "PICK"}
    has_flower = any(k.startswith("FLOWER") for k in kinds)
    has_garden = "GARDEN" in kinds
    has_spill = "SPILL" in kinds
    park = full["park"] or safe["park"]

    consts = []
    if has_flower:
        consts.append("    /** Dwell at a flower with the flower intake down (planner assumed 2.5 s). */\n    public static long FLOWER_PICK_MS = 2500;")
    if has_spill:
        consts.append("    /** Cluster chase per spill (planner assumed 4.0 s + 0.5 s to see it). */\n    public static long SPILL_CHASE_MS = 4000;\n    public static int SPILL_MAX_CLUSTERS = 2;")

    helpers = []
    if has_garden:
        helpers.append('''    /** Intake on, line up at the garden lane's open end, sweep along the wall to the far end. */
    private void garden(Pose entry, Pose exit) {
        robot.intake.intake();
        driveTo(entry);
        follow(line(entry, exit).constant(exit.heading()));
    }''')
    if has_flower:
        helpers.append('''    /** Nose into the flower's bottom with the flower intake down, wait, lift it. */
    private void flower(Pose at) {
        robot.intake.intake();
        driveTo(at);
        if (!robot.intake.isFlowerDown()) robot.intake.toggleFlower();
        robot.waitFor(FLOWER_PICK_MS);
        if (robot.intake.isFlowerDown()) robot.intake.toggleFlower();
    }''')
    if has_spill:
        helpers.append('''    /** Face where the down cell's balls land and chase clusters. False: nothing to chase, skip the load. */
    private boolean spill(Pose look) {
        if (robot.balls == null || !hiveSpilled()) return false;
        robot.intake.intake();
        driveTo(look);
        new ClusterChaser(robot).run(SPILL_MAX_CLUSTERS, SPILL_CHASE_MS);
        return true;
    }

    /** The hive tipped, or the camera couldn't tell (then assume it did). */
    private boolean hiveSpilled() {
        if (robot.hive == null) return true;
        robot.waitWhileWithTimeout(robot.hive::tipping, HIVE_HOLD_LIMIT_MS); // a flip still settling
        return robot.hive.tipCount() > 0 || !robot.hive.seenWithin(1000);
    }''')

    imports = ["import static com.pedropathing.api.Paths.line;", "",
               "import com.acmerobotics.dashboard.config.Config;",
               "import com.pedropathing.math.Pose;",
               "import com.pedropathing.paths.Path;",
               "import com.qualcomm.robotcore.eventloop.opmode.Autonomous;",
               "import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;", "",
               "import org.firstinspires.ftc.teamcode.Robot;",
               "import org.firstinspires.ftc.teamcode.field.BiobuzzField;",
               "import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;",
               "import org.firstinspires.ftc.teamcode.utils.Globals;",
               "import org.firstinspires.ftc.teamcode.utils.Pose2d;",
               "import org.firstinspires.ftc.teamcode.utils.RunMode;",
               "import org.firstinspires.ftc.teamcode.utils.Utils;"]
    if has_spill:
        imports.append("import org.firstinspires.ftc.teamcode.vision.ClusterChaser;")

    def park_decl(name, pl):
        return "    static final Pose %s = %s;" % (name, P(pl["park"], red)) if pl["park"] else ""

    spill_warn = '''
            if (robot.balls == null) telemetry.addLine("No Limelight: spill loads will be skipped");''' if has_spill else ""

    src = f'''package org.firstinspires.ftc.teamcode.opmodes;

{chr(10).join(imports)}

/**
 * {color} planned auto, {NAMES[key]}: {DOCS[key]}
 *
 * Routes come from AutoPlanner (test side): it searched start spots, shot spots, pickup order and
 * headings for the most points that fit in 28.5 s, keeping the whole robot clear of the HIVE frame.
 * Rerun it and regenerate (gen_autos.py) instead of hand-editing poses; AutoRouteTest checks they match.
 *  - FULL FIELD: {full["points"]} pts, {full["time"]:.1f} s modelled. Place: {placement(full["start"], red)}.
 *  - PARTNER-SAFE: {safe["points"]} pts, {safe["time"]:.1f} s modelled, picks and shots on the {"audience (+x)" if red else "rear (-x)"} half
 *    of our side only, the other half left to the partner. Place: {placement(safe["start"], red)}.
 * Choose in INIT: gamepad1 dpad left = full field, dpad right = partner-safe.
 *
 * Each volley aims at the cell the AprilTags say is up; with no tags seen yet, at the cell the plan
 * expects up (each volley tips the hive). A volley that ends past its "latest" time means the rest
 * won't fit: the robot parks instead.
 */
@Config
@Autonomous(name = "{color} Planned: {NAMES[key]}", group = "Planned")
public class {cls} extends LinearOpMode {{
    public static boolean PARTNER_SAFE = false;
    /** Wait after START, e.g. to let a partner clear out. Counts against the time guard. */
    public static long START_DELAY_MS = 0;
    /** A path that hasn't finished by now is abandoned: a robot pinned on a wall never finishes. */
    public static long FOLLOW_TIMEOUT_MS = 4000;
    /** Give the flywheel this long to read READY, then fire at whatever speed it reached. */
    public static long READY_TIMEOUT_MS = 1500;
    /** Feed time with the hive settled; HIVE_HOLD_LIMIT_MS caps the extra wait for flips. */
    public static long SHOOT_MS = 1000, HIVE_HOLD_LIMIT_MS = 1500;
{chr(10).join(consts)}

    static final boolean RED = {"true" if red else "false"};
    static final Pose FULL_START = {P(full["start"], red)};
    static final Pose SAFE_START = {P(safe["start"], red)};
{park_decl("FULL_PARK", full)}
{park_decl("SAFE_PARK", safe)}

    static Pose p(double x, double y, double headingDeg) {{ return new Pose(x, y, Math.toRadians(headingDeg)); }}

    private Robot robot;
    private long startedAt;

    @Override
    public void runOpMode() {{
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(BiobuzzField.Side.{"RED" if red else "BLUE"});

        robot = new Robot(hardwareMap, true); // vision: hive tracker (AprilTags) + ball clusters (Limelight)
        robot.setStopChecker(this::isStopRequested);
        robot.shooter.setShooterBlocker(true);
        boolean safe = PARTNER_SAFE;
        place(safe);

        while (opModeInInit()) {{
            if (gamepad1.dpad_left && safe) place(safe = false);
            if (gamepad1.dpad_right && !safe) place(safe = true);
            robot.update();
            telemetry.addLine("{color} Planned: {NAMES[key]}   (dpad left = full field, right = partner-safe)");
            telemetry.addData("Route", safe ? "PARTNER-SAFE, {safe["points"]} pts" : "FULL FIELD, {full["points"]} pts");
            telemetry.addData("Place", safe ? "{placement(safe["start"], red)}" : "{placement(full["start"], red)}");
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: planned cell" : robot.hive.describe());{spill_warn}
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }}
        if (isStopRequested()) return;

        startedAt = System.currentTimeMillis();
        robot.waitFor(START_DELAY_MS);
        robot.shooter.setManual(false);
        robot.shooter.reqAim(true); // spins up and tracks while driving
        if (safe) runPartnerSafe(); else runFullField();

        robot.shooter.reqStop(true);
        robot.shooter.targetOverride = null;
        if (robot.balls != null) robot.balls.stop();
        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        telemetry.addData("done in (s)", "%.1f", elapsedS());
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }}

    private void runFullField() {{
{route_body(full, red, "FULL_PARK")}
    }}

    private void runPartnerSafe() {{
{route_body(safe, red, "SAFE_PARK")}
    }}

    private void place(boolean safe) {{
        Pose s = safe ? SAFE_START : FULL_START;
        Pose2d start = new Pose2d(s.x(), s.y(), s.heading());
        robot.drivetrain.setPoseEstimate(start);
        Globals.AUTO_ENDING_POSE = start.clone(); // teleop starts from a real pose even if this is stopped early
    }}

    private double elapsedS() {{ return (System.currentTimeMillis() - startedAt) / 1000.0; }}

    /** Straight line from wherever we are, turning the short way. */
    private void driveTo(Pose target) {{
        Pose2d here = Globals.ROBOT_POSITION;
        double h = here.heading + Utils.headingClip(target.heading() - here.heading);
        follow(line(new Pose(here.x, here.y, here.heading), new Pose(target.x(), target.y(), h)).linear(here.heading, h));
    }}

    private void follow(Path path) {{
        robot.drivetrain.follow(path);
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, FOLLOW_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop(); // pinned on something: stop pushing, carry on
    }}

    private void park(Pose spot) {{
        robot.shooter.reqStop(true);
        driveTo(spot);
    }}

    /**
     * Fire everything we carry. side: the cell (+1 = +x) the plan expects up, used only while the camera
     * hasn't seen the hive. Returns false when it ends after latestS: the rest of the plan won't fit.
     */
    private boolean volley(int side, double latestS) {{
        robot.shooter.targetOverride = robot.hive == null || robot.hive.upSide() == 0 ? BiobuzzField.hiveCell(RED, side) : null;
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        // AIMING ignores reqShoot: out of reach of the table speed, fire at the speed it got to.
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        // Only time with the hive settled counts: a flip holds the balls, it doesn't use up the volley.
        long left = SHOOT_MS, last = System.currentTimeMillis(), giveUpAt = last + SHOOT_MS + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {{
            robot.update();
            long now = System.currentTimeMillis();
            if (!robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }}
        robot.shooter.reqStop(true);
        robot.shooter.reqAim(true);
        robot.shooter.targetOverride = null;
        return elapsedS() <= latestS;
    }}
{(chr(10) + chr(10)).join([""] + helpers) if helpers else ""}
}}
'''
    src = re.sub(r"\n{3,}", "\n\n", src)
    open(OUT + cls + ".java", "w").write(src)
    return cls


plans = parse(sys.argv[1])
for key in NAMES:
    for red in (True, False):
        print(gen(key, plans[(key, "full")], plans[(key, "safe")], red))
