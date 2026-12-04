package com.pedropathing.utils;

import java.util.concurrent.TimeUnit;

// shadows Pedro's Timer in unit tests so time only moves when a test moves it
public class Timer {
    public static long now = 0;
    private long startTime;

    public Timer() {
        reset();
    }

    public void reset() {
        startTime = now;
    }

    public long nanoseconds() {
        return now - startTime;
    }

    public double get(TimeUnit unit) {
        return unit.convert(nanoseconds(), TimeUnit.NANOSECONDS);
    }

    public double milliseconds() {
        return get(TimeUnit.MILLISECONDS);
    }

    public double seconds() {
        return nanoseconds() * 1e-9;
    }
}
