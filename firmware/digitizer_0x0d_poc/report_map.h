// USB HID 1.11 report map for the falcon digitizer PoC. Three top-level collections:
// a five-finger touch screen (iOS delivers it as touch with Accessibility > Zoom on at 1x),
// a boot-layout keyboard and consumer keys.
//
// The touch collection is byte-identical to firmware/ios_ble_hid_multitouch of
// chenshaorong0118/ios-hid-multitouch (a12d4b6). Its 57-byte finger slot is also the one
// shinplaster/IceScreenTouch uses (there: 2 slots, Report ID 2). Neither declares In Range,
// Contact Count Maximum (0x55) or Physical Min/Max, so none is declared here.
//
// Over HOGP the report ID travels in the Report Reference descriptor (0x2908), so the
// payload structs below carry no ID byte. All multi-byte fields are little-endian.
#pragma once
#include <stddef.h>
#include <stdint.h>

static constexpr uint8_t RID_TOUCH = 1;
static constexpr uint8_t RID_KEYBOARD = 2;
static constexpr uint8_t RID_CONSUMER = 3;

static constexpr uint16_t TOUCH_AXIS_MAX = 10000;
static constexpr uint8_t TOUCH_ID_MAX = 255;
static constexpr uint8_t TOUCH_MAX_CONTACTS = 5;
static constexpr uint8_t TOUCH_TIP = 0x01;

static constexpr uint8_t KEY_USAGE_MAX = 0x65;
static constexpr uint16_t CONSUMER_USAGE_MAX = 0x03FF;

// One finger slot (6 bytes). Unused slots are all zero.
struct __attribute__((packed)) TouchContact {
  uint8_t flags;      // bit 0 Tip Switch, bits 1-7 padding
  uint8_t contactId;  // 0..255
  uint16_t x;         // 0..10000, left to right
  uint16_t y;         // 0..10000, top to bottom
};
// Input report 1 (31 bytes). No feature report.
struct __attribute__((packed)) TouchReport {
  TouchContact contacts[TOUCH_MAX_CONTACTS];
  uint8_t contactCount;  // slots in use, a lifted one included
};

// One finger (contact 0) in slot 0, down or lifting at (x, y).
constexpr TouchReport touchFrame(bool down, uint16_t x, uint16_t y) {
  TouchReport r{};
  r.contacts[0].flags = down ? TOUCH_TIP : 0;
  r.contacts[0].contactId = 0;
  r.contacts[0].x = x;
  r.contacts[0].y = y;
  r.contactCount = 1;
  return r;
}
// No contacts: the all-zero frame that closes a lift.
constexpr TouchReport touchEmptyFrame() { return TouchReport{}; }

// Input report 2 (8 bytes). Output report 2 is one LED byte.
struct __attribute__((packed)) KeyboardReport {
  uint8_t mods;
  uint8_t reserved;
  uint8_t keys[6];
};
// Input report 3 (2 bytes).
struct __attribute__((packed)) ConsumerReport {
  uint16_t usage;
};

// Finger slot, 57 descriptor bytes.
#define FALCON_FINGER_SLOT \
    0x05, 0x0D,        /*   Usage Page (Digitizers) */ \
    0x09, 0x22,        /*   Usage (Finger) */ \
    0xA1, 0x02,        /*   Collection (Logical) */ \
    0x09, 0x42,        /*     Usage (Tip Switch) */ \
    0x15, 0x00,        /*     Logical Minimum (0) */ \
    0x25, 0x01,        /*     Logical Maximum (1) */ \
    0x75, 0x01,        /*     Report Size (1) */ \
    0x95, 0x01,        /*     Report Count (1) */ \
    0x81, 0x02,        /*     Input (Data, Var, Abs) */ \
    0x75, 0x07,        /*     Report Size (7) */ \
    0x95, 0x01,        /*     Report Count (1) */ \
    0x81, 0x03,        /*     Input (Const, Var, Abs) padding */ \
    0x09, 0x51,        /*     Usage (Contact Identifier) */ \
    0x75, 0x08,        /*     Report Size (8) */ \
    0x95, 0x01,        /*     Report Count (1) */ \
    0x15, 0x00,        /*     Logical Minimum (0) */ \
    0x26, TOUCH_ID_MAX, 0x00,  /* Logical Maximum (255) */ \
    0x81, 0x02,        /*     Input (Data, Var, Abs) */ \
    0x05, 0x01,        /*     Usage Page (Generic Desktop) */ \
    0x09, 0x30,        /*     Usage (X) */ \
    0x15, 0x00,        /*     Logical Minimum (0) */ \
    0x26, TOUCH_AXIS_MAX & 0xFF, TOUCH_AXIS_MAX >> 8,  /* Logical Maximum (10000) */ \
    0x75, 0x10,        /*     Report Size (16) */ \
    0x95, 0x01,        /*     Report Count (1) */ \
    0x81, 0x02,        /*     Input (Data, Var, Abs) */ \
    0x09, 0x31,        /*     Usage (Y) */ \
    0x81, 0x02,        /*     Input (Data, Var, Abs) */ \
    0xC0               /*   End Collection */

static constexpr size_t kTouchMapBytes = 308;

static constexpr uint8_t FALCON_REPORT_MAP[] = {
    // Touch screen, Report ID 1
    0x05, 0x0D,        // Usage Page (Digitizers)
    0x09, 0x04,        // Usage (Touch Screen)
    0xA1, 0x01,        // Collection (Application)
    0x85, RID_TOUCH,   //   Report ID (1)
    FALCON_FINGER_SLOT,
    FALCON_FINGER_SLOT,
    FALCON_FINGER_SLOT,
    FALCON_FINGER_SLOT,
    FALCON_FINGER_SLOT,
    0x05, 0x0D,        //   Usage Page (Digitizers)
    0x09, 0x54,        //   Usage (Contact Count)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, TOUCH_MAX_CONTACTS,  // Logical Maximum (5)
    0x75, 0x08,        //   Report Size (8)
    0x95, 0x01,        //   Report Count (1)
    0x81, 0x02,        //   Input (Data, Var, Abs)
    0xC0,              // End Collection

    // Keyboard, Report ID 2 (same layout as v3.5.0)
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, RID_KEYBOARD,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, KEY_USAGE_MAX, 0x05, 0x07, 0x19, 0x00, 0x29, KEY_USAGE_MAX, 0x81, 0x00,
    0xC0,

    // Consumer control, Report ID 3
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, RID_CONSUMER,
    0x15, 0x00, 0x26, 0xFF, 0x03, 0x19, 0x00, 0x2A, 0xFF, 0x03, 0x75, 0x10, 0x95, 0x01, 0x81, 0x00,
    0xC0,
};
#undef FALCON_FINGER_SLOT

// --- Compile-time descriptor check ---
namespace hidcheck {

enum Kind : uint8_t { IN = 0, OUT = 1, FEAT = 2 };
static constexpr uint8_t kIds = 4;

struct Field {
  bool found;
  uint8_t id;
  uint8_t kind;
  uint16_t bit;    // offset inside its report
  uint8_t size;
  uint8_t count;
  int32_t min;
  int32_t max;
  uint8_t flags;
  uint8_t depth;   // collection depth of the field
  uint8_t seen;    // how many times the usage is declared
};

struct Layout {
  bool valid;
  uint16_t bits[kIds][3];
  uint32_t app[kIds];  // (page << 16) | usage of each top-level collection
  uint32_t hash;       // FNV-1a of the descriptor
};

// Walks the short items. With a wanted (page, usage) it also records its nth occurrence.
// Any other global item (Physical Min/Max, Unit, Push/Pop) makes the map invalid.
constexpr Layout walk(uint16_t wantPage, uint16_t wantUsage, Field *want, uint8_t nth = 0) {
  Layout out{};
  const size_t n = sizeof(FALCON_REPORT_MAP);
  uint16_t page = 0, size = 0, count = 0;
  int32_t min = 0, max = 0;
  uint8_t id = 0, depth = 0, apps = 0;
  uint16_t usages[8] = {};
  uint8_t nUsage = 0;
  bool range = false;
  out.hash = 2166136261u;
  for (size_t i = 0; i < n; i++) out.hash = (out.hash ^ FALCON_REPORT_MAP[i]) * 16777619u;

  for (size_t i = 0; i < n;) {
    const uint8_t b = FALCON_REPORT_MAP[i];
    if (b == 0xFE) return out;  // long items are not used here
    const uint8_t len = (b & 3) == 3 ? 4 : (b & 3);
    const uint8_t type = (b >> 2) & 3;
    const uint8_t tag = b >> 4;
    if (i + 1 + len > n) return out;
    uint32_t u = 0;
    for (uint8_t k = 0; k < len; k++) u |= (uint32_t)FALCON_REPORT_MAP[i + 1 + k] << (8 * k);
    int32_t s = (int32_t)u;
    if (len == 1 && (u & 0x80)) s = (int32_t)u - 0x100;
    if (len == 2 && (u & 0x8000)) s = (int32_t)u - 0x10000;
    i += 1 + len;

    if (type == 1) {  // global
      switch (tag) {
        case 0: page = (uint16_t)u; break;
        case 1: min = s; break;
        case 2: max = s; break;
        case 7: size = (uint16_t)u; break;
        case 8:
          if (u == 0 || u >= kIds) return out;
          id = (uint8_t)u;
          break;
        case 9: count = (uint16_t)u; break;
        default: return out;
      }
    } else if (type == 2) {  // local
      if (tag == 0) {
        if (nUsage >= 8) return out;
        usages[nUsage++] = (uint16_t)u;
      } else if (tag == 1 || tag == 2) {
        range = true;
      } else {
        return out;
      }
    } else if (type == 0) {  // main
      if (tag == 0xA) {
        if (nUsage != 1) return out;
        if (depth == 0) {
          if (u != 1 || apps >= kIds) return out;
          out.app[apps++] = ((uint32_t)page << 16) | usages[0];
        }
        depth++;
      } else if (tag == 0xC) {
        if (depth == 0) return out;
        depth--;
      } else if (tag == 0x8 || tag == 0x9 || tag == 0xB) {
        if (depth == 0 || id == 0 || size == 0 || count == 0) return out;
        const uint8_t kind = tag == 0x8 ? IN : tag == 0x9 ? OUT : FEAT;
        const bool constant = (u & 1) != 0;
        if (!constant) {
          if (!range && nUsage != count) return out;
          if (max <= min) return out;
          // The logical range must fit the field.
          if (min >= 0 && size < 31 && max >= (int32_t)(1u << size)) return out;
          if (want && page == wantPage) {
            for (uint8_t k = 0; k < nUsage; k++) {
              if (usages[k] != wantUsage) continue;
              const uint8_t seen = want->seen;
              if (seen == nth)
                *want = Field{true, id, kind, (uint16_t)(out.bits[id][kind] + k * size),
                              (uint8_t)size, (uint8_t)count, min, max, (uint8_t)u, depth, seen};
              want->seen = (uint8_t)(seen + 1);
            }
          }
        }
        out.bits[id][kind] = (uint16_t)(out.bits[id][kind] + size * count);
      } else {
        return out;
      }
      nUsage = 0;
      range = false;
    } else {
      return out;
    }
  }
  out.valid = depth == 0 && apps == 3;
  return out;
}

constexpr Field field(uint16_t page, uint16_t usage, uint8_t nth = 0) {
  Field f{};
  if (!walk(page, usage, &f, nth).valid) f = Field{};
  return f;
}

// A single-value touch input field with logical range 0..max.
constexpr bool is(uint16_t page, uint16_t usage, uint8_t nth, uint8_t total, uint16_t bit, uint8_t size,
                  int32_t max, uint8_t depth) {
  const Field f = field(page, usage, nth);
  return f.found && f.seen == total && f.id == RID_TOUCH && f.kind == IN && f.bit == bit &&
         f.size == size && f.count == 1 && f.min == 0 && f.max == max && f.flags == 0x02 &&
         f.depth == depth;
}

constexpr bool slotOk(uint8_t n) {
  const uint16_t base = (uint16_t)((offsetof(TouchReport, contacts) + n * sizeof(TouchContact)) * 8);
  return is(0x0D, 0x42, n, 5, base, 1, 1, 2) &&
         is(0x0D, 0x51, n, 5, base + offsetof(TouchContact, contactId) * 8, 8, 255, 2) &&
         is(0x01, 0x30, n, 5, base + offsetof(TouchContact, x) * 8, 16, 10000, 2) &&
         is(0x01, 0x31, n, 5, base + offsetof(TouchContact, y) * 8, 16, 10000, 2);
}

constexpr uint32_t prefixHash(size_t n) {
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < n; i++) h = (h ^ FALCON_REPORT_MAP[i]) * 16777619u;
  return h;
}

}  // namespace hidcheck

static constexpr hidcheck::Layout kReportLayout = hidcheck::walk(0xFFFF, 0xFFFF, nullptr);

static_assert(kReportLayout.valid, "malformed HID report map");
static_assert(sizeof(FALCON_REPORT_MAP) <= 512, "report map exceeds the 512-byte GATT limit");
static_assert(kReportLayout.app[0] == 0x000D0004, "first collection must be Touch Screen");
static_assert(kReportLayout.app[1] == 0x00010006, "second collection must be Keyboard");
static_assert(kReportLayout.app[2] == 0x000C0001, "third collection must be Consumer Control");

static_assert(sizeof(TouchContact) == 6, "finger slot is 6 bytes");
static_assert(sizeof(TouchReport) == 31 && kReportLayout.bits[RID_TOUCH][hidcheck::IN] == 248, "touch input is 31 bytes");
static_assert(kReportLayout.bits[RID_TOUCH][hidcheck::FEAT] == 0, "touch has no feature report");
static_assert(kReportLayout.bits[RID_TOUCH][hidcheck::OUT] == 0, "touch has no output report");
static_assert(sizeof(KeyboardReport) == 8 && kReportLayout.bits[RID_KEYBOARD][hidcheck::IN] == 64, "keyboard input is 8 bytes");
static_assert(kReportLayout.bits[RID_KEYBOARD][hidcheck::OUT] == 8, "keyboard LEDs are 1 byte");
static_assert(kReportLayout.bits[RID_KEYBOARD][hidcheck::FEAT] == 0, "keyboard has no feature report");
static_assert(sizeof(ConsumerReport) == 2 && kReportLayout.bits[RID_CONSUMER][hidcheck::IN] == 16, "consumer input is 2 bytes");
static_assert(kReportLayout.bits[RID_CONSUMER][hidcheck::OUT] == 0 && kReportLayout.bits[RID_CONSUMER][hidcheck::FEAT] == 0,
              "consumer is input only");

static_assert(hidcheck::prefixHash(kTouchMapBytes) == 0xFF8A72B3u && FALCON_REPORT_MAP[kTouchMapBytes - 1] == 0xC0 &&
                  FALCON_REPORT_MAP[kTouchMapBytes + 3] == 0x06,
              "touch collection differs from the reference descriptor");
static_assert(hidcheck::slotOk(0) && hidcheck::slotOk(1) && hidcheck::slotOk(2) && hidcheck::slotOk(3) &&
                  hidcheck::slotOk(4),
              "finger slots");
static_assert(hidcheck::is(0x0D, 0x54, 0, 1, offsetof(TouchReport, contactCount) * 8, 8, 5, 1), "Contact Count");
static_assert(hidcheck::field(0x0D, 0x32).seen == 0, "no In Range");
static_assert(hidcheck::field(0x0D, 0x55).seen == 0, "no Contact Count Maximum");
