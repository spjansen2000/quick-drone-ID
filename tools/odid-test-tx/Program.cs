// Open Drone ID TEST transmitter for Windows.
//
// Broadcasts clearly labelled test Remote ID messages (UAS ID "QDID-TEST-0001")
// over Bluetooth LE so the Quick Drone ID detector can be tested without a drone.
// The simulated drone flies a 60 m circle around the given position.
//
// Usage: dotnet run -- [lat] [lon] [seconds]
// Uses BLE extended advertising on the 1M PHY (Windows 10 2004+ with a capable
// adapter), sending one message pack (Basic ID, Location, System, Operator ID,
// Self-ID) per second. Legacy advertising is too small for that.
using System.Text;
using Windows.Devices.Bluetooth;
using Windows.Devices.Bluetooth.Advertisement;
using Windows.Storage.Streams;

double centerLat = args.Length > 0 ? double.Parse(args[0], System.Globalization.CultureInfo.InvariantCulture) : 51.6764;
double centerLon = args.Length > 1 ? double.Parse(args[1], System.Globalization.CultureInfo.InvariantCulture) : 4.4344;
int seconds = args.Length > 2 ? int.Parse(args[2]) : 120;

var adapter = await BluetoothAdapter.GetDefaultAsync();
if (adapter == null || !adapter.IsLowEnergySupported) { Console.WriteLine("Geen Bluetooth LE adapter gevonden."); return 1; }
if (!adapter.IsExtendedAdvertisingSupported) { Console.WriteLine("Adapter ondersteunt geen extended advertising."); return 1; }

Console.WriteLine($"ODID TESTZENDER - rond {centerLat:F5}, {centerLon:F5} voor {seconds} s (Ctrl+C stopt)");

byte counter = 0;
var start = DateTime.UtcNow;
BluetoothLEAdvertisementPublisher? publisher = null;
int step = 0;
const double radiusM = 60, speed = 6, height = 40, groundAlt = 0;

while ((DateTime.UtcNow - start).TotalSeconds < seconds)
{
    double t = (DateTime.UtcNow - start).TotalSeconds;
    double angle = speed * t / radiusM;                       // radians flown around the circle
    double dLat = radiusM * Math.Cos(angle) / 111320.0;
    double dLon = radiusM * Math.Sin(angle) / (111320.0 * Math.Cos(centerLat * Math.PI / 180));
    double lat = centerLat + dLat, lon = centerLon + dLon;
    double heading = ((angle * 180 / Math.PI) + 90) % 360;   // tangent to the circle, clockwise

    // All messages in one message pack, like a Bluetooth 5 Remote ID module does.
    // Windows picks a new random address for every advertisement, so each one must
    // carry the Basic ID for the detector to keep it as one drone.
    byte[] msg = Pack(
        BasicId("QDID-TEST-0001"),
        Location(lat, lon, groundAlt + height, height, heading, speed, 0),
        SystemMsg(centerLat - 0.0003, centerLon - 0.0003, groundAlt),
        OperatorId("NLD-TEST-OPERATOR"),
        SelfId("TEST laptop zender"));
    step++;

    // Service data (AD type 0x16): UUID(2) + app code(1) + counter(1) + message pack
    var payload = new byte[4 + msg.Length];
    payload[0] = 0xFA; payload[1] = 0xFF;   // UUID 0xFFFA (ASTM Remote ID), little endian
    payload[2] = 0x0D;                      // application code: Open Drone ID
    payload[3] = counter++;                 // message counter
    msg.CopyTo(payload, 4);

    var adv = new BluetoothLEAdvertisement();
    var writer = new DataWriter();
    writer.WriteBytes(payload);
    adv.DataSections.Add(new BluetoothLEAdvertisementDataSection(0x16, writer.DetachBuffer()));

    publisher?.Stop();
    publisher = new BluetoothLEAdvertisementPublisher(adv) { UseExtendedAdvertisement = true };
    publisher.Start();

    if (step % 5 == 1)
        Console.WriteLine($"{t,5:F0} s  pos {lat:F6}, {lon:F6}  koers {heading:F0}");
    await Task.Delay(1000);
}
publisher?.Stop();
Console.WriteLine("Klaar.");
return 0;

// ---------- ASTM F3411 / ASD-STAN EN 4709-002 encoders (protocol version 2) ----------
static byte[] Header(int type) { var m = new byte[25]; m[0] = (byte)((type << 4) | 2); return m; }

static byte[] Pack(params byte[][] messages)
{
    var p = new byte[3 + 25 * messages.Length];
    p[0] = (0xF << 4) | 2;            // message type 0xF = message pack
    p[1] = 25;                        // single message size
    p[2] = (byte)messages.Length;
    for (int i = 0; i < messages.Length; i++) messages[i].CopyTo(p, 3 + 25 * i);
    return p;
}

static void Ascii(byte[] m, int offset, int max, string s)
{
    var b = Encoding.ASCII.GetBytes(s);
    Array.Copy(b, 0, m, offset, Math.Min(b.Length, max));
}

static void I32(byte[] m, int o, int v) => BitConverter.GetBytes(v).CopyTo(m, o);
static void U16(byte[] m, int o, int v) => BitConverter.GetBytes((ushort)v).CopyTo(m, o);
static ushort Alt(double meters) => (ushort)Math.Round((meters + 1000) / 0.5);

static byte[] BasicId(string id)
{
    var m = Header(0);
    m[1] = (1 << 4) | 2;            // ID type 1 = serial number, UA type 2 = multirotor
    Ascii(m, 2, 20, id);
    return m;
}

static byte[] Location(double lat, double lon, double altGeo, double height, double dir, double speed, double vspeed)
{
    var m = Header(1);
    int ew = dir >= 180 ? 1 : 0;
    int speedMult = speed > 63.75 ? 1 : 0;
    m[1] = (byte)((2 << 4) | (0 << 2) | (ew << 1) | speedMult);   // status 2 = airborne, height above take-off
    m[2] = (byte)Math.Round(ew == 1 ? dir - 180 : dir);
    m[3] = (byte)Math.Round(speedMult == 0 ? speed / 0.25 : (speed - 63.75) / 0.75);
    m[4] = unchecked((byte)(sbyte)Math.Round(vspeed / 0.5));
    I32(m, 5, (int)Math.Round(lat * 1e7));
    I32(m, 9, (int)Math.Round(lon * 1e7));
    U16(m, 13, Alt(altGeo));          // pressure altitude
    U16(m, 15, Alt(altGeo));          // geodetic altitude
    U16(m, 17, Alt(height));          // height above take-off
    m[19] = (4 << 4) | 10;            // vertical accuracy <10 m, horizontal <3 m
    m[20] = (4 << 4) | 3;             // baro accuracy <10 m, speed accuracy <0.3 m/s
    var now = DateTime.UtcNow;
    U16(m, 21, (now.Minute * 60 + now.Second) * 10 + now.Millisecond / 100);
    m[23] = 1;                        // timestamp accuracy 0.1 s
    return m;
}

static byte[] SystemMsg(double opLat, double opLon, double opAlt)
{
    var m = Header(4);
    m[1] = (1 << 2) | 1;              // classification EU, operator location = live GNSS
    I32(m, 2, (int)Math.Round(opLat * 1e7));
    I32(m, 6, (int)Math.Round(opLon * 1e7));
    U16(m, 10, 1);                    // area count
    m[12] = 0;                        // area radius
    U16(m, 13, Alt(-1000));           // area ceiling unknown
    U16(m, 15, Alt(-1000));           // area floor unknown
    m[17] = (1 << 4) | 2;             // EU category Open, class C1
    U16(m, 18, Alt(opAlt));
    uint ts = (uint)(DateTime.UtcNow - new DateTime(2019, 1, 1, 0, 0, 0, DateTimeKind.Utc)).TotalSeconds;
    BitConverter.GetBytes(ts).CopyTo(m, 20);
    return m;
}

static byte[] OperatorId(string id)
{
    var m = Header(5);
    m[1] = 0;                         // operator ID type 0
    Ascii(m, 2, 20, id);
    return m;
}

static byte[] SelfId(string text)
{
    var m = Header(3);
    m[1] = 0;                         // description type 0 = text
    Ascii(m, 2, 23, text);
    return m;
}
