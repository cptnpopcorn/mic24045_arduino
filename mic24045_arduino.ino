#include <Wire.h>

enum class mic_register : uint8_t
{
  status = 0,
  setting1 = 1,
  setting2 = 2,
  vout = 3,
  command = 4,
};

using mic_status = __attribute__((packed)) struct
{
  uint8_t power_good : 1;
  uint8_t reserved1 : 2;
  uint8_t enable_pin : 1;
  uint8_t reserved2 : 1;
  uint8_t thermal_warning : 1;
  uint8_t thermal_shutdown : 1;
  uint8_t over_current : 1;
};

using mic_setting1 = __attribute__((packed)) struct
{
  uint8_t reserved : 3;
  uint8_t switching_frequency : 3;
  uint8_t current_limit : 2;
};

using mic_setting2 =  __attribute__((packed)) struct
{
  uint8_t soft_start_rate : 2;
  uint8_t voltage_margins : 2;
  uint8_t startup_delay : 3;
  uint8_t reserved : 1;
};

uint8_t mic_encode_vout(float v) noexcept
{
  if (v < .64f) return 0x00;
  if (v < 1.28f) return static_cast<uint8_t>((v - .64f) * ((1.f + .0025f) / .005f));
  if (v < 1.95f) return 0x80 + static_cast<uint8_t>((v - 1.28f) * ((1.f + .005f) / .01f));
  if (v < 3.45f) return 0xC3 + static_cast<uint8_t>((v - 1.95f) * ((1.f + .015f) / .03f));
  if (v < 4.75) return 0xF4;
  if (v < 5.25) return 0xF5 + static_cast<uint8_t>((v - 4.75f) * ((1.f + .025f) / .05f));
  return 0xFF;
}

float mic_decode_vout(uint8_t e) noexcept
{
  if (e < 0x80) return .64f + e * .005f;
  if (e < 0xC3) return 1.28f + (e - 0x80) * .01f;
  if (e < 0xF5) return 1.95f + (e - 0xC3) * .03f;
  return 4.75f + (e - 0xF5) * 0.05f;
}

void print_field(const char* name, uint8_t bit)
{
  Serial.print(name);
  Serial.print(": ");
  Serial.print(bit);
  Serial.println();
}

void print(const mic_status& s)
{
  print_field("overcurrent", s.over_current);
  print_field("thermal shutdown", s.thermal_shutdown);
  print_field("thermal warning", s.thermal_warning);
  print_field("enable pin", s.enable_pin);
  print_field("power good", s.power_good);
}

void print(const mic_setting1& s)
{
  print_field("current limit", s.current_limit);
  print_field("switching frequency", s.switching_frequency);
}

void print(const mic_setting2& s)
{
  print_field("startup delay", s.startup_delay);
  print_field("voltage margins", s.voltage_margins);
  print_field("soft start rate", s.soft_start_rate);
}

enum class mic_write_result : uint8_t
{
  success = 0,
  buffer_full = 1,
  address_nacked = 2,
  data_nacked = 3,
  unspecified = 4,
  timeout = 5,
};

class mic_transmission final
{
public:
  mic_transmission(uint8_t addr, uint8_t stop) : stop{stop} { Wire.beginTransmission(addr); }

  mic_transmission(const mic_transmission&) = delete;  
  mic_transmission& operator =(const mic_transmission&) = delete;

  uint8_t write(uint8_t data) { return Wire.write(data); };

  ~mic_transmission() { end(); };

  void end()
  {
    if (is_end) return;

    r = static_cast<mic_write_result>(Wire.endTransmission(stop));
    is_end = true;
  }

  mic_write_result result() const noexcept { return r; };

private:
  bool is_end { false };
  mic_write_result r { mic_write_result::unspecified };
  uint8_t stop;
};

template<class T, class U> __attribute__((packed)) struct mic_data_conv { union { T input; U output; }; };
template<class T> T mic_data_decode(uint8_t encoded) { return mic_data_conv<uint8_t, T>{encoded}.output; }
template<class T> uint8_t mic_data_encode(const T& decoded) { return mic_data_conv<T, uint8_t>{decoded}.output; }

template<class T> struct register_read final
{
  bool is_success() const noexcept { return write_result == mic_write_result::success && is_read_success; };

  template<class U> register_read<U> decode() const { return { write_result, is_read_success, mic_data_decode<U>(value) }; }; 

  mic_write_result write_result;
  bool is_read_success;
  T value;
};

class mic_24045 final
{
public:

  register_read<mic_status> read_status() { return read(mic_register::status).decode<mic_status>(); }
  register_read<mic_setting1> read_setting1() { return read(mic_register::setting1).decode<mic_setting1>(); }
  register_read<mic_setting2> read_setting2() { return read(mic_register::setting2).decode<mic_setting2>(); }

  register_read<float> read_vout()
  {
    const auto e = read(mic_register::vout);
    return { e.write_result, e.is_read_success, mic_decode_vout(e.value) };
  }

  mic_write_result write(const mic_setting1& s) { return write(mic_register::setting1, mic_data_encode(s)); }
  mic_write_result write(const mic_setting2& s) { return write(mic_register::setting2, mic_data_encode(s)); }
  mic_write_result write_vout(float v) { return write(mic_register::vout, mic_encode_vout(v)); }

  register_read<uint8_t> read(mic_register reg)
  {
    mic_transmission tx(mic_i2c_addr, 0);
    if (tx.write(static_cast<uint8_t>(reg)) != 1) return { mic_write_result::buffer_full, false, 0 };
    tx.end();
    if (tx.result() != mic_write_result::success) return { tx.result() };

    const auto numRead = Wire.requestFrom(mic_i2c_addr, (uint8_t)1);
    if (numRead != 1) return { tx.result() };

    return { tx.result(), true, Wire.read() };
  }

  mic_write_result write(mic_register reg, uint8_t data)
  {
    mic_transmission tx(mic_i2c_addr, 1);

    const auto reg_written = tx.write(static_cast<uint8_t>(reg));
    if (reg_written != 1) return mic_write_result::buffer_full;

    const auto data_written = tx.write(data);
    if (data_written != 1) return mic_write_result::buffer_full;

    tx.end();
    return tx.result();
  }

private:
  const uint8_t mic_i2c_addr = 0x50;
};

 mic_24045 mic {};

void setup() {
  Wire.begin();
  Wire.setClock(400000);
  Serial.begin(1000000);
  Serial.println("initialized");
  Serial.flush();

  Serial.println("setting voltage to 1V");
  mic.write_vout(1.0f);
}

void loop() {

  const auto status = mic.read_status();
  if (status.is_success())
  {
    Serial.println("status\n------");
    print(status.value);
    Serial.println();
  }

  const auto setting1 = mic.read_setting1();
  if (setting1.is_success())
  {
    Serial.println("setting1\n--------");
    print(setting1.value);
    Serial.println();
  }

  const auto setting2 = mic.read_setting2();
  if (setting1.is_success())
  {
    Serial.println("setting2\n--------");
    print(setting2.value);
    Serial.println();
  }

  const auto v = mic.read_vout();
  if (v.is_success())
  {
    Serial.print("vout = ");
    Serial.print(v.value);
    Serial.println();
    Serial.println();
  }

  delay(2000);
  return;
}
