package info.openrocket.core.file.rasaero;

import info.openrocket.core.logging.WarningSet;
import info.openrocket.core.database.motor.ThrustCurveMotorSet;
import info.openrocket.core.file.motor.AbstractMotorLoader;
import info.openrocket.core.motor.ThrustCurveMotor;
import info.openrocket.core.startup.Application;

import java.util.ArrayList;
import java.util.List;

public abstract class RASAeroMotorsLoader {
    /** Motors added explicitly with {@link #addMotorToCache}. They are searched first. */
    private static final List<ThrustCurveMotor> addedMotors = new ArrayList<>();
    /**
     * Motors of the OpenRocket motor database, loaded lazily. Null when not loaded: a failed or
     * empty load is not cached, and the list is dropped after each import (see
     * {@link #clearDatabaseMotors()}) so that motors the user adds later are found.
     */
    private static List<ThrustCurveMotor> databaseMotors = null;

    /**
     * Returns a RASAero motor from the motor string of its RASAero file.
     * 
     * @param motorString The motor string of the RASAero file, e.g. "1/4A2 (AP)".
     * @param warnings    The warning set to add import warnings to.
     * @return The motor, or null if not found.
     */
    public static synchronized ThrustCurveMotor getMotorFromRASAero(String motorString, WarningSet warnings) {
        if (motorString == null) {
            return null;
        }
        /*
         * RASAero file motor strings are formatted as "<motorName>  (<manufacturer>)"
         */
        String[] split = motorString.split("\\s{2}");
        if (split.length != 2) {
            return null;
        }
        String motorName = AbstractMotorLoader.removeDelay(split[0]);
        String manufacturer = split[1].replaceAll("^\\(|\\)$", ""); // Remove beginning and ending parenthesis

        ThrustCurveMotor motor = findMotor(addedMotors, motorName, manufacturer);
        if (motor != null) {
            return motor;
        }
        if (databaseMotors == null) {
            List<ThrustCurveMotor> loaded = loadMotorsFromOpenRocketDatabase(warnings);
            if (!loaded.isEmpty()) {
                databaseMotors = loaded;
            }
        }
        if (databaseMotors != null) {
            motor = findMotor(databaseMotors, motorName, manufacturer);
            if (motor != null) {
                return motor;
            }
        }
        warnings.add("Could not find motor '" + motorString
                + "' in the OpenRocket motors database. Please add it manually.");
        return null;
    }

    private static ThrustCurveMotor findMotor(List<ThrustCurveMotor> motors, String motorName, String manufacturer) {
        for (ThrustCurveMotor motor : motors) {
            if (motorName.equals(motor.getDesignation()) && motor.getManufacturer().matches(manufacturer)) {
                return motor;
            }
        }
        return null;
    }

    /**
     * Add a motor directly to the internal cache. Used for loading motors
     * from external files (e.g., rasp.eng) in test environments where the
     * Application motor database may not be a singleton. Added motors take
     * precedence over the OpenRocket motor database.
     *
     * @param motor the motor to add
     */
    public static synchronized void addMotorToCache(ThrustCurveMotor motor) {
        addedMotors.add(motor);
    }

    /**
     * Drops the cached copy of the OpenRocket motor database, so that the next import reads it
     * again. Motors added with {@link #addMotorToCache} are kept.
     */
    public static synchronized void clearDatabaseMotors() {
        databaseMotors = null;
    }

    /**
     * Call this method when you don't need the RASAero motors anymore to free
     * memory. This also removes the motors added with {@link #addMotorToCache}.
     */
    public static synchronized void clearAllMotors() {
        addedMotors.clear();
        databaseMotors = null;
    }

    // Not currently used for importing, because it causes some compatibility issues
    // when e.g. wanting to open the RASAero motor
    // in the motor selection table (because it is not present there).
    // It's probably also better to load OR-native motors.
    // But I'll leave this in, in case it's needed in the future.
    /**
     * Loads all motors available for RASAero export.
     * <p>
     * Historically this loaded motors from a bundled {@code RASAero_Motors.eng} file. That file is no longer shipped;
     * these motors are now part of the normal OpenRocket motor database.
     * 
     * @param warnings The warning set to add import warnings to.
     * @return the loaded motors
     */
    public static List<ThrustCurveMotor> loadAllRASAeroMotors(WarningSet warnings) {
        return loadMotorsFromOpenRocketDatabase(warnings);
    }

    private static List<ThrustCurveMotor> loadMotorsFromOpenRocketDatabase(WarningSet warnings) {
        List<ThrustCurveMotor> motors = new ArrayList<>();
        try {
            List<ThrustCurveMotorSet> database = Application.getThrustCurveMotorSetDatabase().getMotorSets();
            for (ThrustCurveMotorSet set : database) {
                motors.addAll(set.getMotors());
            }
        } catch (Exception e) {
            if (warnings != null) {
                warnings.add("Unable to load motors from the OpenRocket motor database: " + e.getMessage());
            }
        }
        return motors;
    }

}
