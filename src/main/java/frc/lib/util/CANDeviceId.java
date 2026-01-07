package frc.lib.util;

/***
 * From Team 254
 */
public class CANDeviceId
{
    private final int id;
    private final String bus;

    /**
     * Constructs a CANDeviceId with the given ID and bus name.
     * 
     * @param id
     * @param bus
     */
    public CANDeviceId(int id, String bus)
    {
        this.id = id;
        this.bus = bus;
    }

    /**
     * Constructs a CANDeviceId with the given ID and an empty bus name.
     * 
     * @param deviceNumber
     */
    public CANDeviceId(int deviceNumber)
    {
        this(deviceNumber, "");
    }

    /**
     * Returns the Address/Id of the CAN device.
     * 
     * @return
     */
    public int getId()
    {
        return id;
    }

    /**
     * Returns the bus name of the CAN device.
     * 
     * @return
     */
    public String getBus()
    {
        return bus;
    }

    public boolean equals(CANDeviceId other)
    {
        return other.id == id && other.bus == bus;
    }
}