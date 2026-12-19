package com.pedropathing.ivy.commands;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.utils.Timer;

// shadows Ivy's Commands in unit tests so waits run on the same clock as Timer
public class Commands {
    public static CommandBuilder waitMs(double ms) {
        Timer timer = new Timer();
        return new CommandBuilder().setStart(timer::reset).setDone(() -> timer.milliseconds() >= ms);
    }

    public static CommandBuilder instant(Runnable runnable) {
        return new CommandBuilder().setStart(runnable).setDone(() -> true);
    }

    public static CommandBuilder infinite(Runnable runnable) {
        return new CommandBuilder().setExecute(runnable).setDone(() -> false);
    }
}
