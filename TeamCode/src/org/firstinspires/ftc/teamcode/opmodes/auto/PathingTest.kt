package org.firstinspires.ftc.teamcode.opmodes.auto

import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import org.firstinspires.ftc.teamcode.Bot
import org.firstinspires.ftc.teamcode.pathing.paths.HermitePath
import org.firstinspires.ftc.teamcode.localization.Pose

@Autonomous(name = "Pathing Test", group = "Testing")
class PathingTest : OpMode() {
    enum class State {
        INIT,
        RUNNING,
        DONE
    }

    private var state: State = State.INIT

    override fun init() {
        Bot.initialize(hardwareMap, telemetry)

        Bot.telemetry.addData("Target Velocity", 0.0)
        Bot.telemetry.addData("Current Velocity", 0.0)
        Bot.telemetry.update()
    }

    override fun loop() {
        when (state) {
            State.INIT -> {
                Bot.follower.path = HermitePath.Builder()
                    .addPoint(Pose(0.0, 0.0), Pose(50.0, 0.0))
                    .addPoint(Pose(50.0, 100.0), Pose(50.0, 0.0))
                    .build()
                Bot.follower.start()
                state = State.RUNNING
            }
            State.RUNNING -> {
                if (Bot.follower.done) state = State.DONE
                // Telemetry updates
                Bot.telemetry.addData("Target Velocity", Bot.follower.targetState!!.v)
                Bot.telemetry.addData("Current Velocity", Bot.localizer.velocity.getLength())
                Bot.telemetry.update()
            }
            State.DONE -> {
                requestOpModeStop()
            }
        }
        Bot.update()
    }

    override fun stop() {
        Bot.stop()
    }
}