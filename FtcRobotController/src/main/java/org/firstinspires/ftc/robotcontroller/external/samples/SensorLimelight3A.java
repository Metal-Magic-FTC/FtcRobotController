
/*
Copyright (c) 2024 Limelight Vision

All rights reserved.

Redistribution and use in source and binary forms, with or without modification,
are permitted subject to the conditions in the original Limelight sample license.
*/

package org.firstinspires.ftc.robotcontroller.external.samples;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

@TeleOp(name = "Sensor: Limelight3A", group = "Sensor")
@Disabled
public class SensorLimelight3A extends LinearOpMode {

    private Limelight3A limelight;

    // Identify alliance from AprilTag ID
    private String getAllianceFromTagID(int tagID) {

        if (tagID >= 30 && tagID <= 37) {
            return "RED";
        }

        if (tagID >= 38 && tagID <= 45) {
            return "BLUE";
        }

        return "UNKNOWN";
    }

    // Identify which CELL the AprilTag belongs to
    private String getTagLocation(int tagID) {

        if (tagID >= 30 && tagID <= 33) {
            return "RED - FAR SIDE";
        }

        if (tagID >= 34 && tagID <= 37) {
            return "RED - AUDIENCE SIDE";
        }

        if (tagID >= 38 && tagID <= 41) {
            return "BLUE - AUDIENCE SIDE";
        }

        if (tagID >= 42 && tagID <= 45) {
            return "BLUE - FAR SIDE";
        }

        return "UNKNOWN";
    }

    @Override
    public void runOpMode() throws InterruptedException {

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(0);

        /*
         * Starts polling for data.
         */
        limelight.start();

        telemetry.addData(">", "Robot Ready. Press Play.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            LLStatus status = limelight.getStatus();

            telemetry.addData("Name", "%s",
                    status.getName());

            telemetry.addData("LL", "Temp: %.1fC, CPU: %.1f%%, FPS: %d",
                    status.getTemp(), status.getCpu(), (int) status.getFps());

            telemetry.addData("Pipeline", "Index: %d, Type: %s",
                    status.getPipelineIndex(), status.getPipelineType());

            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {

                // Access general information
                Pose3D botpose = result.getBotpose();

                double captureLatency = result.getCaptureLatency();
                double targetingLatency = result.getTargetingLatency();
                double parseLatency = result.getParseLatency();

                telemetry.addData("LL Latency", captureLatency + targetingLatency);
                telemetry.addData("Parse Latency", parseLatency);

                telemetry.addData("PythonOutput",
                        java.util.Arrays.toString(result.getPythonOutput()));

                telemetry.addData("tx", result.getTx());
                telemetry.addData("txnc", result.getTxNC());
                telemetry.addData("ty", result.getTy());
                telemetry.addData("tync", result.getTyNC());

                telemetry.addData("Botpose", botpose.toString());

                // Access barcode results
                List<LLResultTypes.BarcodeResult> barcodeResults =
                        result.getBarcodeResults();

                for (LLResultTypes.BarcodeResult br : barcodeResults) {
                    telemetry.addData("Barcode", "Data: %s", br.getData());
                }

                // Access classifier results
                List<LLResultTypes.ClassifierResult> classifierResults =
                        result.getClassifierResults();

                for (LLResultTypes.ClassifierResult cr : classifierResults) {
                    telemetry.addData("Classifier",
                            "Class: %s, Confidence: %.2f",
                            cr.getClassName(), cr.getConfidence());
                }

                // Access detector results
                List<LLResultTypes.DetectorResult> detectorResults =
                        result.getDetectorResults();

                for (LLResultTypes.DetectorResult dr : detectorResults) {
                    telemetry.addData("Detector",
                            "Class: %s, Area: %.2f",
                            dr.getClassName(), dr.getTargetArea());
                }

                // Access AprilTag results and differentiate RED / BLUE
                List<LLResultTypes.FiducialResult> fiducialResults =
                        result.getFiducialResults();

                if (fiducialResults.isEmpty()) {

                    telemetry.addData("AprilTag", "No AprilTags detected");

                } else {

                    for (LLResultTypes.FiducialResult fr : fiducialResults) {

                        int tagID = fr.getFiducialId();

                        String alliance = getAllianceFromTagID(tagID);
                        String location = getTagLocation(tagID);

                        telemetry.addData("AprilTag ID", tagID);
                        telemetry.addData("Alliance", alliance);
                        telemetry.addData("Tag Location", location);
                        telemetry.addData("Family", fr.getFamily());

                        telemetry.addData("Horizontal Angle",
                                "%.2f degrees", fr.getTargetXDegrees());

                        telemetry.addData("Vertical Angle",
                                "%.2f degrees", fr.getTargetYDegrees());
                    }
                }

                // Access color results
                List<LLResultTypes.ColorResult> colorResults =
                        result.getColorResults();

                for (LLResultTypes.ColorResult cr : colorResults) {
                    telemetry.addData("Color",
                            "X: %.2f, Y: %.2f",
                            cr.getTargetXDegrees(),
                            cr.getTargetYDegrees());
                }

            } else {

                telemetry.addData("Limelight", "No data available");
            }

            telemetry.update();
        }

        limelight.stop();
    }
}
