#define DT_DRV_COMPAT cirque_pinnacle_zfilter

// #include <zephyr/init.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/spi.h>

LOG_MODULE_REGISTER(pinnacle_zfilter, CONFIG_INPUT_LOG_LEVEL);

#define PINNACLE_READ (BIT(7) | BIT(5))
#define PINNACLE_WRITE BIT(7)
static inline uint8_t reg_access(const uint8_t flag, const uint8_t addr) {
  return flag | addr;
}
#define PINNACLE_FILLER_BYTE 0xFB
#define PINNACLE_AUTO_INCREMENT 0xFC

#define PINNACLE_REG_FIRMWARE_ID 0x00
#define PINNACLE_REG_FIRMWARE_VERSION 0x01
#define PINNACLE_REG_STATUS1 0x02
#define PINNACLE_REG_SYS_CONFIG1 0x03
#define PINNACLE_REG_FEED_CONFIG1 0x04
#define PINNACLE_REG_FEED_CONFIG2 0x05
// RESERVED 0x06
#define PINNACLE_REG_CAL_CONFIG1 0x07
#define PINNACLE_CAL_CONFIG1_CALIBRATE BIT(0)
#define PINNACLE_REG_Z_IDLE 0x0A
#define PINNACLE_REG_PACKET_BYTE0 0x12
#define PINNACLE_REG_PACKET_BYTE1 0x13
#define PINNACLE_REG_PACKET_BYTE2 0x14
#define PINNACLE_REG_ERA_VALUE 0x1B
#define PINNACLE_REG_ERA_HIGH_BYTE 0x1C
#define PINNACLE_REG_ERA_LOW_BYTE 0x1D
#define PINNACLE_REG_ERA_CONTROL 0x1E

#define PINNACLE_ERA_REG_X_AXIS_WIDE_Z_MIN 0x0149
#define PINNACLE_ERA_REG_Y_AXIS_WIDE_Z_MIN 0x0168

#define PINNACLE_FIRMWARE_ID 0x07

// Status1 (register 0x02 data)
#define PINNACLE_STATUS1_SW_DR BIT(2)
#define PINNACLE_STATUS1_SW_CC BIT(3)

// I have no idea where are people finding this value other than the reference
// implementation. Where is the documentation for this?
#define PINNACLE_ERA_REG_CONFIG 0x0187

// SysConfig1 (register 0x03 data)
#define PINNACLE_SYS_CONFIG1_RESET BIT(0)
#define PINNACLE_SYS_CONFIG1_SHUTDOWN BIT(1)
#define PINNACLE_SYS_CONFIG1_SLEEP_ENABLE BIT(2)

// FeedConfig1 (register 0x04 data)
#define PINNACLE_FEED_CONFIG1_FEED_ENABLE BIT(0)
#define PINNACLE_FEED_CONFIG1_DATA_MODE_ABSOLUTE BIT(1)
#define PINNACLE_FEED_CONFIG1_FILTER_DISABLE BIT(2)
#define PINNACLE_FEED_CONFIG1_X_DISABLE BIT(3)
#define PINNACLE_FEED_CONFIG1_Y_DISABLE BIT(4)
// UNUSED BIT(5)
#define PINNACLE_FEED_CONFIG1_X_INVERT BIT(6)
#define PINNACLE_FEED_CONFIG1_Y_INVERT BIT(7)

// FeedConfig2 (register 0x05 data)
#define PINNACLE_FEED_CONFIG2_INTELLIMOUSE_ENABLE BIT(0)
#define PINNACLE_FEED_CONFIG2_ALL_TAPS_DISABLE BIT(1)
#define PINNACLE_FEED_CONFIG2_SECONDARY_TAP_DISABLE BIT(2)
#define PINNACLE_FEED_CONFIG2_SCROLL_DISABLE BIT(3)
#define PINNACLE_FEED_CONFIG2_GLIDE_EXTEND_DISABLE BIT(4)
// UNUSED BIT(5)
// UNUSED BIT(6)
#define PINNACLE_FEED_CONFIG2_SWAP_X_AND_Y BIT(7)

#define PINNACLE_ERA_CONTROL_READ BIT(0)
#define PINNACLE_ERA_CONTROL_WRITE BIT(1)
// #define PINNACLE_ERA_CONTROL_READ_AUTO_INCREMENT BIT(2)
// #define PINNACLE_ERA_CONTROL_WRITE_AUTO_INCREMENT BIT(3)
#define PINNACLE_ERA_CONTROL_COMPLETE 0x00

#define PINNACLE_CALIBRATION_TIMEOUT_MS 300
#define PINNACLE_CALIBRATION_POLL_MS 10
#define PINNACLE_CALIBRATION_RETRY_COUNT \
  (PINNACLE_CALIBRATION_TIMEOUT_MS / PINNACLE_CALIBRATION_POLL_MS)

#define PINNACLE_ERA_RETRY_COUNT 20
#define PINNACLE_ERA_POLL_MS 10

#define PINNACLE_RESET_DELAY_MS 30
#define PINNACLE_STATUS_CLEAR_DELAY_US 50
#define PINNACLE_INIT_RETRY_DELAY_MS 100

#define PINNACLE_MAX_PACKETS_PER_WORK 16
#define PINNACLE_ERROR_RETRY_MS 20
#define PINNACLE_WORKQ_PRIORITY K_PRIO_PREEMPT(10)
#define PINNACLE_WORKQ_STACK_SIZE 1024

#define X_MAX 2048 // exclusive, actual max report 2047
#define Y_MAX 1536 // exclusive, actual max report 1535

#define XLEN 9
#define YLEN 7
#define MAP_SCALE_SHIFT 7
#define MAP_SCALE (1 << MAP_SCALE_SHIFT) // = 128
// clang-format off
const uint8_t ZMAP[YLEN][XLEN] = {
  {5,  7,  9, 10, 12, 13, 14, 14, 14},
  {8, 10, 12, 13, 15, 16, 17, 18, 18},
  {10, 12, 14, 16, 18, 19, 20, 21, 21},
  {11, 14, 16, 18, 20, 22, 23, 24, 24},
  {13, 15, 18, 20, 22, 24, 26, 27, 27},
  {14, 16, 19, 21, 24, 26, 28, 29, 30},
  {14, 17, 19, 22, 24, 26, 28, 30, 32},
};                                       // clang-format on

// fixed point with 10bit frac
#define SHIFT 10
#define ONE (1 << SHIFT)
#define HALF (1 << (SHIFT - 1))
#define MAP_SCALE_INV (1 << (SHIFT - MAP_SCALE_SHIFT))
static uint32_t lerp(uint32_t a, uint32_t b, uint32_t t) {
  return (a * (ONE - t) + b * t) >> SHIFT;
}
// NOTE: assumes x and y are in a valid range
static uint8_t zmap_lerp(uint16_t x, uint16_t y) {
  // mirror other 3 quadrants so that we only have to think about one quadrant
  if (x >= X_MAX / 2) {
    x = (X_MAX - 1) - x;
  }
  if (y >= Y_MAX / 2) {
    y = (Y_MAX - 1) - y;
  }

  uint32_t x_idx = x / MAP_SCALE;
  uint32_t y_idx = y / MAP_SCALE;
  uint32_t tx = ((x - MAP_SCALE * x_idx) << SHIFT) * MAP_SCALE_INV >> SHIFT;
  uint32_t ty = ((y - MAP_SCALE * y_idx) << SHIFT) * MAP_SCALE_INV >> SHIFT;

  uint32_t z00 = (uint32_t)ZMAP[y_idx][x_idx] << SHIFT;
  uint32_t z01 = (uint32_t)ZMAP[y_idx][x_idx + 1] << SHIFT;
  uint32_t z10 = (uint32_t)ZMAP[y_idx + 1][x_idx] << SHIFT;
  uint32_t z11 = (uint32_t)ZMAP[y_idx + 1][x_idx + 1] << SHIFT;

  uint32_t z0t = lerp(z00, z01, tx);
  uint32_t z1t = lerp(z10, z11, tx);

  return (lerp(z0t, z1t, ty) + HALF) >> SHIFT;
}

struct abs_touch {
  uint16_t x;
  uint16_t y;
  uint16_t z;
};
static bool is_valid(struct abs_touch *touch) {
  return touch->z > zmap_lerp(touch->x, touch->y);
}

struct pinnacle_bus {
  union {
    struct spi_dt_spec spi;
    struct i2c_dt_spec i2c;
  };
  int (*read)(const struct device *device, const uint8_t addr, uint8_t *buffer,
              const uint8_t len);
  int (*write)(const struct device *device, const uint8_t addr,
               const uint8_t value);
};

enum adc_sensitivity {
  X1,
  X2,
  X3,
  X4,
};

struct pinnacle_zfilter_config {
  const struct pinnacle_bus bus;
  const struct gpio_dt_spec data_ready_gpios;

  enum adc_sensitivity sensitivity;
  bool invert_x;
  bool invert_y;

  // z idle packet count is always 1. instead of using the number of packets as
  // pseudo-timing data, downstream input processor should rely on zephyr's
  // `ticks` and conversion macro/fn.

  uint16_t clamp_x_min;
  uint16_t clamp_x_max;
  uint16_t clamp_y_min;
  uint16_t clamp_y_max;

  uint16_t x_div;
  uint16_t y_div;

  k_thread_stack_t *work_q_stack;
  size_t work_q_stack_size;

  uint8_t x_axis_z_min;
  uint8_t y_axis_z_min;
};

struct axis {
  int16_t init_raw;
  int16_t prev;
};

struct pinnacle_zfilter_data {
  struct device *device;
  struct gpio_callback gpio_callback;
  struct k_work_delayable callback_work;
  struct k_work_q work_q;
  bool was_invalid;
  bool bus_error;

  struct axis x;
  struct axis y;
  int16_t z;
};

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)
static int pinnacle_spi_read(const struct device *device, const uint8_t addr,
                             uint8_t *buffer, const uint8_t len) {
  const struct pinnacle_zfilter_config *config = device->config;

  // send data:
  // READ addr, AUTO_INCREMENT..., FILLER
  // The final filler byte is required by the Pinnacle SPI protocol to
  // terminate the transfer and avoid leaving the auto-increment state active
  // for the next transaction.
  uint8_t send_bytes[len + 3];
  send_bytes[0] = reg_access(PINNACLE_READ, addr);
  memset(&send_bytes[1],
         (len == 1) ? PINNACLE_FILLER_BYTE : PINNACLE_AUTO_INCREMENT, len + 1);
  send_bytes[len + 2] = PINNACLE_FILLER_BYTE;
  const struct spi_buf send_buf[1] = {{
      .buf = send_bytes,
      .len = len + 3,
  }};
  const struct spi_buf_set send = {
      .buffers = send_buf,
      .count = 1,
  };

  const struct spi_buf recv_buf[2] = {
      {.buf = NULL, .len = 3},
      {.buf = buffer, .len = len},
  };
  const struct spi_buf_set recv = {
      .buffers = recv_buf,
      .count = 2,
  };
  return spi_transceive_dt(&config->bus.spi, &send, &recv);
}
#endif // DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)
static int pinnacle_i2c_read(const struct device *device, const uint8_t addr,
                             uint8_t *buffer, const uint8_t len) {
  const struct pinnacle_zfilter_config *config = device->config;

  return i2c_burst_read_dt(&config->bus.i2c, reg_access(PINNACLE_READ, addr),
                           buffer, len);
}
#endif // DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)
static int pinnacle_spi_write(const struct device *device, const uint8_t addr,
                              const uint8_t value) {
  const struct pinnacle_zfilter_config *config = device->config;

  uint8_t send_bytes[2] = {reg_access(PINNACLE_WRITE, addr), value};
  const struct spi_buf send_buf[1] = {{
      .buf = send_bytes,
      .len = 2,
  }};
  const struct spi_buf_set send = {.buffers = send_buf, .count = 1};
  return spi_write_dt(&config->bus.spi, &send);
}
#endif // DT_ANY_INST_ON_BUS_STATUS_OKAY(spi)

#if DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)
static int pinnacle_i2c_write(const struct device *device, const uint8_t addr,
                              const uint8_t value) {
  const struct pinnacle_zfilter_config *config = device->config;

  return i2c_reg_write_byte_dt(&config->bus.i2c,
                               reg_access(PINNACLE_WRITE, addr), value);
}
#endif // DT_ANY_INST_ON_BUS_STATUS_OKAY(i2c)

static inline int pinnacle_clear_status(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  return config->bus.write(device, PINNACLE_REG_STATUS1, 0);
}

static int pinnacle_clear_status_sync(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code = pinnacle_clear_status(device);
  if (return_code < 0) {
    return return_code;
  }
  k_usleep(PINNACLE_STATUS_CLEAR_DELAY_US);

  uint8_t status;
  return_code = config->bus.read(device, PINNACLE_REG_STATUS1, &status, 1);
  if (return_code < 0) {
    return return_code;
  }
  if (status == 0xFF || (status & PINNACLE_STATUS1_SW_CC)) {
    return -EIO;
  }
  return 0;
}

static int pinnacle_write_verified(const struct device *device,
                                   const uint8_t reg, const uint8_t value) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code = config->bus.write(device, reg, value);
  if (return_code < 0) {
    return return_code;
  }

  uint8_t readback;
  return_code = config->bus.read(device, reg, &readback, 1);
  if (return_code < 0) {
    return return_code;
  }
  if (readback != value) {
    return -EIO;
  }
  return 0;
}

static int pinnacle_wait_for_calibration(const struct device *device,
                                         const bool forced) {
  const struct pinnacle_zfilter_config *config = device->config;
  int last_error = 0;

  for (int i = 0; i < PINNACLE_CALIBRATION_RETRY_COUNT; i++) {
    uint8_t status;
    int return_code =
        config->bus.read(device, PINNACLE_REG_STATUS1, &status, 1);
    if (return_code < 0) {
      last_error = return_code;
      k_msleep(PINNACLE_CALIBRATION_POLL_MS);
      continue;
    }
    last_error = 0;
    if (status != 0xFF && (status & PINNACLE_STATUS1_SW_CC)) {
      if (!forced) {
        return 0;
      }
      uint8_t cal_config;
      return_code =
          config->bus.read(device, PINNACLE_REG_CAL_CONFIG1, &cal_config, 1);
      if (return_code < 0) {
        last_error = return_code;
      } else if (cal_config == 0xFF) {
        last_error = -EIO;
      } else if (!(cal_config & PINNACLE_CAL_CONFIG1_CALIBRATE)) {
        return 0;
      }
    }
    k_msleep(PINNACLE_CALIBRATION_POLL_MS);
  }

  return last_error < 0 ? last_error : -ETIMEDOUT;
}

static int pinnacle_era_read(const struct device *device, const uint16_t addr,
                             uint8_t *buffer) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code;

  return_code = config->bus.write(device, PINNACLE_REG_ERA_HIGH_BYTE,
                                  (uint8_t)(addr >> 8));
  if (return_code < 0)
    return return_code;
  return_code = config->bus.write(device, PINNACLE_REG_ERA_LOW_BYTE,
                                  (uint8_t)(addr & 0xFF));
  if (return_code < 0)
    return return_code;
  return_code = config->bus.write(device, PINNACLE_REG_ERA_CONTROL,
                                  PINNACLE_ERA_CONTROL_READ);
  if (return_code < 0)
    return return_code;

  uint8_t control_code = 0xFF;
  int retry;
  for (retry = 0; retry < PINNACLE_ERA_RETRY_COUNT; retry++) {
    return_code =
        config->bus.read(device, PINNACLE_REG_ERA_CONTROL, &control_code, 1);
    if (return_code < 0)
      return return_code;

    if (control_code == PINNACLE_ERA_CONTROL_COMPLETE)
      break;
    k_msleep(PINNACLE_ERA_POLL_MS);
  }
  if (retry == PINNACLE_ERA_RETRY_COUNT) {
    return -ETIMEDOUT;
  }

  return_code = config->bus.read(device, PINNACLE_REG_ERA_VALUE, buffer, 1);
  if (return_code < 0)
    return return_code;

  return pinnacle_clear_status_sync(device);
}

static int pinnacle_era_write(const struct device *device, const uint16_t addr,
                              uint8_t value) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code;

  return_code = config->bus.write(device, PINNACLE_REG_ERA_VALUE, value);
  if (return_code < 0)
    return return_code;
  return_code = config->bus.write(device, PINNACLE_REG_ERA_HIGH_BYTE,
                                  (uint8_t)(addr >> 8));
  if (return_code < 0)
    return return_code;
  return_code = config->bus.write(device, PINNACLE_REG_ERA_LOW_BYTE,
                                  (uint8_t)(addr & 0xFF));
  if (return_code < 0)
    return return_code;
  return_code = config->bus.write(device, PINNACLE_REG_ERA_CONTROL,
                                  PINNACLE_ERA_CONTROL_WRITE);
  if (return_code < 0)
    return return_code;

  uint8_t control_code = 0xFF;
  int retry;
  for (retry = 0; retry < PINNACLE_ERA_RETRY_COUNT; retry++) {
    return_code =
        config->bus.read(device, PINNACLE_REG_ERA_CONTROL, &control_code, 1);
    if (return_code < 0)
      return return_code;

    if (control_code == PINNACLE_ERA_CONTROL_COMPLETE)
      break;
    k_msleep(PINNACLE_ERA_POLL_MS);
  }
  if (retry >= PINNACLE_ERA_RETRY_COUNT) {
    return -ETIMEDOUT;
  }

  return pinnacle_clear_status_sync(device);
}

static int pinnacle_era_write_read(const struct device *device,
                                   const uint16_t addr, const uint8_t value,
                                   uint8_t *readback) {
  int return_code = pinnacle_era_write(device, addr, value);
  if (return_code < 0) {
    return return_code;
  }
  return pinnacle_era_read(device, addr, readback);
}

// @param packet 4 byte buffer that contains packet
static inline struct abs_touch packet_to_abs_touch(uint8_t *packet) {
  struct abs_touch touch;
  // byte1: xxxxxxxx (x low bits)
  // byte2: yyyyyyyy (y low bits)
  // byte3: yyyyxxxx (y high bits and x high bits)
  // byte4: __zzzzzz (z)
  touch.x = packet[0] | ((packet[2] & 0b00001111) << 8);
  touch.y = packet[1] | ((packet[2] & 0b11110000) << 4);
  touch.z = packet[3] & 0b00111111;
  return touch;
}

static inline void clamp_touch(const struct device *device,
                               struct abs_touch *touch) {
  const struct pinnacle_zfilter_config *config = device->config;

  touch->x = CLAMP(touch->x, config->clamp_x_min, config->clamp_x_max - 1);
  touch->y = CLAMP(touch->y, config->clamp_y_min, config->clamp_y_max - 1);
}

static inline int16_t axis_div(int16_t min, int16_t init, int16_t div,
                               int16_t value) {
  return (init - min) / div + (value - init) / div;
}

// Returns 1 if more status work may be pending, 0 if there is no data pending,
// and a negative errno if the bus transaction failed.
static int pinnacle_zfilter_fetch_and_report(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  struct pinnacle_zfilter_data *data = device->data;
  uint8_t packet[4];
  int return_code;

  uint8_t status;
  return_code = config->bus.read(device, PINNACLE_REG_STATUS1, &status, 1);
  if (return_code < 0) {
    if (!data->bus_error) {
      data->bus_error = true;
      LOG_ERR("failed to read status (%d)", return_code);
    }
    return return_code;
  }
  if (status == 0xFF) {
    if (!data->bus_error) {
      data->bus_error = true;
      LOG_ERR("invalid status 0xff");
    }
    return -EIO;
  }
  if (!(status & PINNACLE_STATUS1_SW_DR)) {
    if (status & PINNACLE_STATUS1_SW_CC) {
      // SW_CC alone holds HW_DR high, so clear it for the next IRQ edge.
      return_code = pinnacle_clear_status_sync(device);
      if (return_code < 0) {
        if (!data->bus_error) {
          data->bus_error = true;
          LOG_ERR("failed to clear SW_CC (%d)", return_code);
        }
        return return_code;
      }
      data->bus_error = false;
      return 1;
    }
    data->bus_error = false;
    return 0;
  }
  data->bus_error = false;

  return_code = config->bus.read(device, PINNACLE_REG_PACKET_BYTE2, packet, 4);
  if (return_code < 0) {
    if (!data->bus_error) {
      data->bus_error = true;
      LOG_ERR("failed to read packet (%d)", return_code);
    }
    // Try to clear SW_DR so that the next report can generate another edge
    // interrupt. If this also fails, the work handler will retry later.
    (void)pinnacle_clear_status(device);
    return return_code;
  }

  return_code = pinnacle_clear_status(device);
  if (return_code < 0) {
    if (!data->bus_error) {
      data->bus_error = true;
      LOG_ERR("failed to clear status (%d)", return_code);
    }
    // Keep processing the already fetched packet; the work handler will retry
    // the status clear so the data-ready line cannot stay stuck active.
  }

  struct abs_touch touch = packet_to_abs_touch(packet);
  clamp_touch(device, &touch);

  bool valid = is_valid(&touch);
  LOG_DBG("raw x=%u y=%u z=%u valid=%d", (unsigned)touch.x,
          (unsigned)touch.y, (unsigned)touch.z, valid);

  if (valid) {
    if (data->was_invalid) { // touch just started
      data->x.init_raw = touch.x;
      data->x.prev = (touch.x - config->clamp_x_min) / config->x_div;
      data->y.init_raw = touch.y;
      data->y.prev = (touch.y - config->clamp_y_min) / config->y_div;
      (void)input_report_rel(device, INPUT_REL_X, 0, false, K_NO_WAIT);
      (void)input_report_rel(device, INPUT_REL_Y, 0, false, K_NO_WAIT);
    } else {
      int16_t x_now = axis_div(config->clamp_x_min, data->x.init_raw,
                               config->x_div, touch.x);
      int16_t y_now = axis_div(config->clamp_y_min, data->y.init_raw,
                               config->y_div, touch.y);
      int16_t x_delta = x_now - data->x.prev;
      int16_t y_delta = y_now - data->y.prev;
      LOG_DBG("delta x=%d y=%d", x_delta, y_delta);
      if (input_report_rel(device, INPUT_REL_X, x_delta, false, K_NO_WAIT) <
          0) {
        return return_code < 0 ? return_code : 1;
      }
      data->x.prev = x_now;
      if (input_report_rel(device, INPUT_REL_Y, y_delta, false, K_NO_WAIT) <
          0) {
        return return_code < 0 ? return_code : 1;
      }
      data->y.prev = y_now;
    }
    (void)input_report_abs(device, INPUT_ABS_Z, touch.z, true, K_NO_WAIT);
    data->was_invalid = false;
  } else {
    if (data->was_invalid) {
      // do nothing
    } else {
      // (0, 0, 0) to indicate that the finger is lifted, set `was_invalid` to
      // `true` so that this report does not get sent multiple times.
      data->was_invalid = true;
      (void)input_report_rel(device, INPUT_REL_X, 0, false, K_NO_WAIT);
      (void)input_report_rel(device, INPUT_REL_Y, 0, false, K_NO_WAIT);
      (void)input_report_abs(device, INPUT_ABS_Z, 0, true, K_NO_WAIT);
    }
  }

  return return_code < 0 ? return_code : 1;
}

static void pinnacle_zfilter_work_handler(struct k_work *work) {
  struct k_work_delayable *dwork =
      CONTAINER_OF(work, struct k_work_delayable, work);
  struct pinnacle_zfilter_data *data =
      CONTAINER_OF(dwork, struct pinnacle_zfilter_data, callback_work);

  int return_code = 0;
  for (int i = 0; i < PINNACLE_MAX_PACKETS_PER_WORK; i++) {
    return_code = pinnacle_zfilter_fetch_and_report(data->device);
    if (return_code <= 0) {
      break;
    }
  }

  if (return_code < 0) {
    k_work_reschedule_for_queue(&data->work_q, &data->callback_work,
                                K_MSEC(PINNACLE_ERROR_RETRY_MS));
  } else if (return_code > 0) {
    // More packets may still be pending. Yield to let other work run, then
    // drain them instead of relying on a new edge interrupt.
    k_work_reschedule_for_queue(&data->work_q, &data->callback_work, K_NO_WAIT);
  }
}

static void pinnacle_zfilter_gpio_callback(const struct device *device,
                                           struct gpio_callback *gpio_callback,
                                           uint32_t pins) {
  struct pinnacle_zfilter_data *data =
      CONTAINER_OF(gpio_callback, struct pinnacle_zfilter_data, gpio_callback);

  k_work_reschedule_for_queue(&data->work_q, &data->callback_work, K_NO_WAIT);
}

static inline uint8_t pinnacle_construct_feed_config1(const bool invert_x,
                                                      const bool invert_y) {
  uint8_t feed_config1 = PINNACLE_FEED_CONFIG1_FEED_ENABLE |
                         PINNACLE_FEED_CONFIG1_DATA_MODE_ABSOLUTE;
  feed_config1 |= invert_x ? PINNACLE_FEED_CONFIG1_X_INVERT : 0x00;
  feed_config1 |= invert_y ? PINNACLE_FEED_CONFIG1_Y_INVERT : 0x00;
  return feed_config1;
}

static inline uint8_t pinnacle_construct_feed_config2() {
  uint8_t feed_config2 = PINNACLE_FEED_CONFIG2_ALL_TAPS_DISABLE |
                         PINNACLE_FEED_CONFIG2_SECONDARY_TAP_DISABLE |
                         PINNACLE_FEED_CONFIG2_SCROLL_DISABLE |
                         PINNACLE_FEED_CONFIG2_GLIDE_EXTEND_DISABLE;
  return feed_config2;
}

static int pinnacle_set_sensitivity(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code;

  uint8_t value;
  return_code = pinnacle_era_read(device, PINNACLE_ERA_REG_CONFIG, &value);
  if (return_code < 0) {
    LOG_ERR("failed to read ADC sensitivity (%d)", return_code);
    return return_code;
  }
  if (value == 0xFF) {
    LOG_ERR("invalid ADC sensitivity 0xff");
    return -EIO;
  }

  value &= 0b00111111;
  switch (config->sensitivity) {
  case X2:
    value |= 1 << 6;
    break;
  case X3:
    value |= 2 << 6;
    break;
  case X4:
    value |= 3 << 6;
    break;
  case X1:
  default:
    break;
  }

  uint8_t readback;
  return_code =
      pinnacle_era_write_read(device, PINNACLE_ERA_REG_CONFIG, value,
                              &readback);
  if (return_code < 0) {
    LOG_ERR("failed to update ADC sensitivity (%d)", return_code);
    return return_code;
  }
  if (readback != value) {
    LOG_ERR("ADC sensitivity readback 0x%02x, expected 0x%02x", readback,
            value);
    return -EIO;
  }
  return 0;
}

static int pinnacle_tune_axis(const struct device *device, const uint16_t addr,
                              const uint8_t value, const char *axis) {
  uint8_t readback;
  int return_code =
      pinnacle_era_write_read(device, addr, value, &readback);
  if (return_code < 0) {
    LOG_ERR("failed to update %s WideZMin (%d)", axis, return_code);
    return return_code;
  }
  if (readback == 0xFF && value != 0xFF) {
    LOG_ERR("invalid %s WideZMin 0xff", axis);
    return -EIO;
  }
  if (readback != value) {
    LOG_WRN("%s WideZMin readback 0x%02x, expected 0x%02x", axis, readback,
            value);
  }
  return 0;
}

static int pinnacle_tune_edge_sensitivity(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;

  int return_code =
      pinnacle_tune_axis(device, PINNACLE_ERA_REG_X_AXIS_WIDE_Z_MIN,
                         config->x_axis_z_min, "X-axis");
  if (return_code < 0) {
    return return_code;
  }
  return pinnacle_tune_axis(device, PINNACLE_ERA_REG_Y_AXIS_WIDE_Z_MIN,
                            config->y_axis_z_min, "Y-axis");
}

static int pinnacle_recalibrate(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code;
  uint8_t value;

  // Clear stale reset/ERA SW_CC so forced calibration sees a fresh one.
  return_code = pinnacle_clear_status_sync(device);
  if (return_code < 0) {
    LOG_ERR("failed to clear stale status before recalibration (%d)",
            return_code);
    return return_code;
  }

  return_code = config->bus.read(device, PINNACLE_REG_CAL_CONFIG1, &value, 1);
  if (return_code < 0) {
    LOG_ERR("failed to read CalConfig1 (%d)", return_code);
    return return_code;
  }
  if (value == 0xFF) {
    LOG_ERR("invalid CalConfig1 0xff");
    return -EIO;
  }
  value |= PINNACLE_CAL_CONFIG1_CALIBRATE;
  return_code = config->bus.write(device, PINNACLE_REG_CAL_CONFIG1, value);
  if (return_code < 0) {
    LOG_ERR("failed to write CalConfig1 (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_wait_for_calibration(device, true);
  if (return_code < 0) {
    LOG_ERR("recalibration did not complete (%d)", return_code);
    return return_code;
  }
  return 0;
}

static int pinnacle_init_gpio_callback(const struct device *device) {
  struct pinnacle_zfilter_data *data = device->data;
  const struct pinnacle_zfilter_config *config = device->config;
  const struct gpio_dt_spec *gpio = &config->data_ready_gpios;

  data->device = (struct device *)device;
  k_work_init_delayable(&data->callback_work, pinnacle_zfilter_work_handler);
  int return_code;

  if (!gpio_is_ready_dt(gpio)) {
    LOG_ERR("gpio %s(pin %d) is not ready", gpio->port->name, gpio->pin);
    return -ENODEV;
  };

  return_code = gpio_pin_configure_dt(gpio, GPIO_INPUT);
  if (return_code < 0) {
    LOG_ERR("failed to configure for %s(pin %d)", gpio->port->name, gpio->pin);
    return return_code;
  }

  gpio_init_callback(&data->gpio_callback, pinnacle_zfilter_gpio_callback,
                     BIT(gpio->pin));

  return_code = gpio_add_callback(gpio->port, &data->gpio_callback);
  if (return_code < 0) {
    LOG_ERR("failed to add callback for %s(pin %d)", gpio->port->name,
            gpio->pin);
    return return_code;
  }

  static const struct k_work_queue_config queue_config = {
      .name = "pinnacle_zfilter",
  };
  k_work_queue_init(&data->work_q);
  k_work_queue_start(&data->work_q, config->work_q_stack,
                     config->work_q_stack_size, PINNACLE_WORKQ_PRIORITY,
                     &queue_config);

  return_code = gpio_pin_interrupt_configure_dt(gpio, GPIO_INT_EDGE_TO_ACTIVE);
  if (return_code < 0) {
    LOG_ERR("failed to configure interrupt for %s(pin %d)", gpio->port->name,
            gpio->pin);
    return return_code;
  }

  return 0;
}

static int pinnacle_zfilter_hardware_init(const struct device *device) {
  const struct pinnacle_zfilter_config *config = device->config;
  int return_code;
  uint8_t firmware_info[2];

  return_code =
      config->bus.read(device, PINNACLE_REG_FIRMWARE_ID, firmware_info, 2);
  if (return_code < 0) {
    LOG_ERR("failed to read firmware info (%d)", return_code);
    return return_code;
  }

  if (firmware_info[0] == 0x00 || firmware_info[0] == 0xFF) {
    LOG_ERR("invalid firmware id 0x%02x", firmware_info[0]);
    return -EIO;
  }
  if (firmware_info[0] != PINNACLE_FIRMWARE_ID) {
    LOG_ERR("unsupported firmware id 0x%02x", firmware_info[0]);
    return -ENODEV;
  }

  LOG_DBG("firmware id: 0x%02x, version: 0x%02x", firmware_info[0],
          firmware_info[1]);

  return_code = pinnacle_clear_status_sync(device);
  if (return_code < 0) {
    LOG_ERR("failed to clear status (%d)", return_code);
    return return_code;
  }

  return_code = config->bus.write(device, PINNACLE_REG_SYS_CONFIG1,
                                  PINNACLE_SYS_CONFIG1_RESET);
  if (return_code < 0) {
    LOG_ERR("failed to write reset to SysConfig1 (%d)", return_code);
    return return_code;
  }

  k_msleep(PINNACLE_RESET_DELAY_MS);

  return_code = pinnacle_wait_for_calibration(device, false);
  if (return_code < 0) {
    LOG_ERR("calibration failed (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_clear_status_sync(device);
  if (return_code < 0) {
    LOG_ERR("failed to clear status (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_write_verified(device, PINNACLE_REG_FEED_CONFIG1, 0);
  if (return_code < 0) {
    LOG_ERR("failed to disable feed (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_set_sensitivity(device);
  if (return_code < 0) {
    return return_code;
  }

  return_code = pinnacle_tune_edge_sensitivity(device);
  if (return_code < 0) {
    return return_code;
  }

  return_code = pinnacle_recalibrate(device);
  if (return_code < 0) {
    return return_code;
  }

  return_code = pinnacle_clear_status_sync(device);
  if (return_code < 0) {
    LOG_ERR("failed to clear status (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_write_verified(device, PINNACLE_REG_SYS_CONFIG1, 0);
  if (return_code < 0) {
    LOG_ERR("failed to write SysConfig1 (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_write_verified(
      device, PINNACLE_REG_FEED_CONFIG2,
      pinnacle_construct_feed_config2());
  if (return_code < 0) {
    LOG_ERR("failed to write FeedConfig2 (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_write_verified(device, PINNACLE_REG_Z_IDLE, 1);
  if (return_code < 0) {
    LOG_ERR("failed to write ZIdle (%d)", return_code);
    return return_code;
  }

  return_code = pinnacle_write_verified(
      device, PINNACLE_REG_FEED_CONFIG1,
      pinnacle_construct_feed_config1(config->invert_x, config->invert_y));
  if (return_code < 0) {
    LOG_ERR("failed to write FeedConfig1 (%d)", return_code);
    return return_code;
  }

  return 0;
}

static int pinnacle_zfilter_init(const struct device *device) {
  struct pinnacle_zfilter_data *data = device->data;

  data->was_invalid = true;
  data->bus_error = false;

  int return_code = pinnacle_zfilter_hardware_init(device);
  if (return_code < 0 && return_code != -ENODEV) {
    LOG_WRN("hardware init failed (%d), retrying", return_code);
    k_msleep(PINNACLE_INIT_RETRY_DELAY_MS);
    return_code = pinnacle_zfilter_hardware_init(device);
  }
  if (return_code < 0) {
    return return_code;
  }

  return_code = pinnacle_init_gpio_callback(device);
  if (return_code < 0) {
    return return_code;
  }

  // Consume any packet that was already pending before interrupts were
  // enabled.
  k_work_reschedule_for_queue(&data->work_q, &data->callback_work, K_NO_WAIT);
  return 0;
}

// clang-format off
#define PINNACLE_ZFILTER_INST(n)                                               \
  K_THREAD_STACK_DEFINE(pinnacle_zfilter_workq_stack_##n,                     \
                        PINNACLE_WORKQ_STACK_SIZE);                            \
  static struct pinnacle_zfilter_data pinnacle_zfilter_data_##n;               \
  static struct pinnacle_zfilter_config pinnacle_zfilter_config_##n = {        \
      COND_CODE_1(DT_INST_ON_BUS(n, i2c),                                      \
                  (.bus = {.i2c = I2C_DT_SPEC_INST_GET(n),                     \
                           .read = pinnacle_i2c_read,                          \
                           .write = pinnacle_i2c_write}, ),                    \
                  ())                                                          \
      COND_CODE_1(                                                             \
          DT_INST_ON_BUS(n, spi),                                              \
          (.bus = {.spi = SPI_DT_SPEC_INST_GET(                                \
                       n, (SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB |             \
                           SPI_MODE_CPHA | SPI_WORD_SET(8)),                   \
                       0),                                                     \
                   .read = pinnacle_spi_read,                                  \
                   .write = pinnacle_spi_write}, ),                            \
          ())                                                                  \
      .data_ready_gpios = GPIO_DT_SPEC_INST_GET_OR(n, data_ready_gpios, {}),   \
      .sensitivity = DT_INST_ENUM_IDX(n, sensitivity),                         \
      .invert_x = DT_INST_PROP(n, invert_x),                                   \
      .invert_y = DT_INST_PROP(n, invert_y),                                   \
      .clamp_x_min = DT_INST_PROP(n, clamp_x_min),                             \
      .clamp_x_max = DT_INST_PROP(n, clamp_x_max),                             \
      .clamp_y_min = DT_INST_PROP(n, clamp_y_min),                             \
      .clamp_y_max = DT_INST_PROP(n, clamp_y_max),                             \
      .x_div = DT_INST_PROP(n, x_div),                                         \
      .y_div = DT_INST_PROP(n, y_div),                                         \
      .work_q_stack = pinnacle_zfilter_workq_stack_##n,                        \
      .work_q_stack_size =                                                     \
          K_THREAD_STACK_SIZEOF(pinnacle_zfilter_workq_stack_##n),             \
      .x_axis_z_min = DT_INST_PROP(n, x_axis_z_min),                           \
      .y_axis_z_min = DT_INST_PROP(n, y_axis_z_min),                           \
  };                                                                           \
  DEVICE_DT_INST_DEFINE(                                                       \
      n, pinnacle_zfilter_init, NULL, &pinnacle_zfilter_data_##n,              \
      &pinnacle_zfilter_config_##n, POST_KERNEL, CONFIG_INPUT_INIT_PRIORITY,   \
      NULL);                                                                   \
  BUILD_ASSERT(DT_INST_PROP(n, clamp_x_min) < DT_INST_PROP(n, clamp_x_max),    \
               "assert failed: clamp-x-min < clamp-x-max");                    \
  BUILD_ASSERT(DT_INST_PROP(n, clamp_y_min) < DT_INST_PROP(n, clamp_y_max),    \
               "assert failed: clamp-y-min < clamp-y-max");                    \
  BUILD_ASSERT(DT_INST_PROP(n, clamp_x_max) <= X_MAX,                          \
               "assert failed: clamp-x-max < X_MAX(2048)");                    \
  BUILD_ASSERT(DT_INST_PROP(n, clamp_y_max) <= Y_MAX,                          \
               "assert failed: clamp-y-max < Y_MAX(1536)");                    \
  BUILD_ASSERT(DT_INST_PROP(n, x_div) > 0,                                     \
               "assert failed: x-div > 0");                                    \
  BUILD_ASSERT(DT_INST_PROP(n, y_div) > 0,                                     \
               "assert failed: y-div > 0");
// clang-format on
DT_INST_FOREACH_STATUS_OKAY(PINNACLE_ZFILTER_INST)
