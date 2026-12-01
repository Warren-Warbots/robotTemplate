package frc.robot.vision;

import java.util.HashMap;

public class VisionSubsystem {


    private String[] limelightNames = { "limelight" }; // add limelight code

    private HashMap<String, Double> lastAddedVisionTimestampMap = new HashMap<String, Double>();

    
        
    public VisionSubsystem() {
        // i guess we need a constructor

    }

    private void collectInputs() {
        // for the logs duh
    }

    public void periodic() {
        collectInputs();

    }


}
