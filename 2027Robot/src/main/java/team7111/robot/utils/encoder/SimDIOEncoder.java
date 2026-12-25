package team7111.robot.utils.encoder;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.QuadratureEncoderSim;

public class SimDIOEncoder implements GenericEncoder {

    private QuadratureEncoderSim encoderSim;
    private org.wpilib.hardware.rotation.QuadratureEncoder encoder;

    private SimDIOEncoder(int channel){
        encoder = new org.wpilib.hardware.rotation.QuadratureEncoder(channel, channel + 1);
        encoderSim = new QuadratureEncoderSim(encoder);
    }

    @Override
    public Rotation2d getPosition() {
        return Rotation2d.fromDegrees(encoder.getDistance());
    }

    @Override
    public void setPosition(Rotation2d rotation) {
        encoderSim.setDistance(rotation.getRotations());
    }

}
