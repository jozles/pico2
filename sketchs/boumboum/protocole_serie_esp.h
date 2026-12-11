// protocole.h
// Display orders sent to the ESP32-2432S028 board ("Cheap Yellow Display", ST7789 LCD 320 x 240).
// This file holds everything a sender needs to drive the board, from any system.
// It is shared by the ESP32 program (C) and the Pico program (C++): only #define and comments.

#ifndef PROTOCOLE_H
#define PROTOCOLE_H

#include <stdint.h>

// =====================================================================================
// 1. Link
// =====================================================================================
// UART, 8 data bits, no parity, 1 stop bit, LNK_UART_BAUD bit/s.
// ESP32 side, connector P3 (GND, IO35, IO22, IO21):
//   - IO35: data received by the ESP32 (UART2 RX);
//   - IO22: "ready" output (UART2 RTS): low = the ESP32 can receive, high = stop sending;
//   - GND.
//   Connector CN1 (GND, IO22, IO27, 3V3): IO27 is reserved for data sent by the ESP32 (not used yet).
//   Connector P5 (CH340 USB serial) stays free for programming and the console.
// Wiring example with the Pico 2 (UART0):
//   Pico GP16 (TX)  -> ESP32 IO35
//   ESP32 IO22      -> Pico GP18 (CTS, hardware flow control)
//   Pico GP17 (RX)  reserved for the data sent by the ESP32
//   GND             -> GND
// An optional 10 kohm pull-up from IO35 to 3V3 removes the link errors seen while the Pico starts.

#define LNK_UART_BAUD       4000000     // 2000000 if errors appear (same value on both sides)
#define LNK_PIN_RX          35          // ESP32 pin receiving the orders
#define LNK_PIN_RTS         22          // ESP32 "ready" pin: low = ready to receive

// =====================================================================================
// 2. Packets
// =====================================================================================
// packet = LNK_SYNC, length of the orders part (2 bytes, low first), orders, sum (8 bits)
// The sum is the 8-bit sum of the bytes of the orders part only.
// A packet with a wrong length or a wrong sum is dropped; the ESP32 then waits for LNK_SYNC.
// A 0 byte where an order letter is expected ends the orders part (padding allowed).

#define LNK_SYNC            0xA5
#define LNK_PKT_HDR         3           // LNK_SYNC + 2-byte length
#define LNK_PKT_MAX         2048        // largest orders part of a packet (bytes)

// =====================================================================================
// 3. Flow control and delays
// =====================================================================================
// The ESP32 raises its "ready" pin (RTS) when LNK_RTS_THRESH bytes wait in its UART FIFO,
// and lowers it when it can receive again. The sender must stop while the pin is high
// (hardware CTS on the sender, or polling the pin between bytes).
// Silence of LNK_GAP_MS inside a packet: the ESP32 drops the packet and waits for LNK_SYNC.
// Advice for the sender: if the "ready" pin stays high for more than 100 ms (ESP32 off,
// restarting or absent), drop the packets until it is low again instead of waiting.

#define LNK_RTS_THRESH      100         // bytes in the ESP32 UART FIFO that raise RTS
#define LNK_GAP_MS          20          // silence that drops a packet being received (ms)

// =====================================================================================
// 4. Orders
// =====================================================================================
// order = letter, n (2 bytes, low first), n data bytes
// All 2-byte values are sent low byte first. Coordinates in pixels, origin at the
// top-left corner of the screen, x to the right (0..319), y downwards (0..239).
// Colors: RGB565 values as expected by the screen (see section 7, RGB565 macro).
// Colors (K) and font (P) stay in force until changed; at start-up: white on black, font 1.
//
//   T  text        n = 0..LNK_TEXT_MAX   UTF-8 text at the current position, in the current
//                                        colors and font; the position moves to the end of it.
//                                        May hold the codes of section 5.
//   P  font        n = 1   font number: 0 = small 6 x 10, 1 = 8 x 16, 2 = 16 x 32,
//                          3 = 8 x 16 tripled (24 x 48), 4 = 16 x 32 doubled (32 x 64)
//   A  position    n = 4   x, y: top-left corner of the next character cell
//   C  clear       n = 8   x, y, w, h: rectangle filled with the background color
//   K  colors      n = 4   fg (drawing color), bg (background color)
//   G  pixels      n = 6 * k (k = 1..LNK_GRAPH_MAX_PIX)   k groups of x, y, color
//   Z  zone        n = 4   scrolling zone over the full width: y (2 bytes), number of lines
//                          (1 byte, 1..LNK_SCROLL_MAX_LINES), pitch in pixels (1 byte);
//                          the zone is cleared with the background color
//   U  scroll up   n = 0..LNK_TEXT_MAX   the zone moves up one line, the text (as for T, in the
//                                        current colors and font) is written on the new bottom line
//   D  scroll down n = 0..LNK_TEXT_MAX   the zone moves down one line, the text is written on
//                                        the new top line
//   B  pictogram   n = 3 + bytes   number (0..LNK_ICON_NB-1), width, height (1 byte each), then
//                          the pixels: 1 bit per pixel, 1 = drawing color, 0 = background color,
//                          leftmost pixel in bit 7, each row starts on a new byte;
//                          bytes = height * ((width + 7) / 8) <= LNK_ICON_MAX_BYTES.
//                          Loading a number again replaces the pictogram. All the pictograms
//                          together must fit in LNK_ICON_POOL_BYTES.
//   J  draw pictogram  n = 5   number (1 byte), x, y: top-left corner; current colors;
//                              the text position does not change

#define LNK_HDR_SIZE        3           // order: letter + 2-byte length

#define LNK_CMD_TEXT        'T'
#define LNK_CMD_FONT        'P'
#define LNK_CMD_POS         'A'
#define LNK_CMD_CLEAR       'C'
#define LNK_CMD_COLOR       'K'
#define LNK_CMD_GRAPH       'G'
#define LNK_CMD_ZONE        'Z'
#define LNK_CMD_UP          'U'
#define LNK_CMD_DOWN        'D'
#define LNK_CMD_BITMAP      'B'
#define LNK_CMD_ICON_AT     'J'
// Letters not listed here are free for later orders (I is not used).

// Limits
#define LNK_TEXT_MAX        160         // bytes of UTF-8 text in one T, U or D order
#define LNK_GRAPH_MAX_PIX   320         // pixels in one G order
#define LNK_GRAPH_PIX_SIZE  6           // x, y, color: 2 bytes each
#define LNK_SCROLL_MAX_LINES 24         // lines of a scrolling zone (240 / 10 with font 0)
#define LNK_ICON_NB         128         // pictograms 0..127
#define LNK_ICON_MAX_BYTES  512         // pixel bytes of one pictogram
#define LNK_ICON_POOL_BYTES 32768       // pixel bytes of all the loaded pictograms

// =====================================================================================
// 5. Codes inside a text (T, U, D)
// =====================================================================================
// Pictogram: LNK_ICON_BOTTOM, LNK_ICON_TOP or LNK_ICON_MIDDLE, then LNK_ICON_CODE(number).
//   The pictogram is drawn at its real size (no enlargement), in the current colors of the text;
//   the part of the character cell it does not cover is filled with the background color;
//   the parts outside the cell are drawn too. The text goes on after its width.
//   A pictogram that is not loaded draws nothing (no error).
// Color: LNK_TXT_FG or LNK_TXT_BG, then LNK_PAL_CODE(palette number): new drawing or
//   background color for the rest of the text. LNK_TXT_KCOL (no parameter): back to the two
//   colors set by K. A color change lasts until the end of the text: the next order starts
//   again from the colors set by K.
// Errors (DEC_ERR_VALUE, the text is still drawn): a code at the end of the text, a code followed
//   by a byte lower than 0x80, a palette number beyond the palette.
// Codes 0x07..0x1F are free for later use (shown as '?' for now).
// With snprintf: snprintf(buf, len, "%c%cVol", LNK_TXT_FG, LNK_PAL_CODE(LNK_PAL_RED));
// In a C string literal, cut the string after a \x code: "\x04\x82" "85 %".

#define LNK_ICON_BOTTOM     0x01        // bottom of the pictogram on the baseline of the letters
#define LNK_ICON_TOP        0x02        // top of the pictogram on the top of the character cell
#define LNK_ICON_MIDDLE     0x03        // centered on the cell height (odd remainder at the bottom)
#define LNK_TXT_FG          0x04        // drawing color, followed by LNK_PAL_CODE(n)
#define LNK_TXT_BG          0x05        // background color, followed by LNK_PAL_CODE(n)
#define LNK_TXT_KCOL        0x06        // back to the colors set by K
#define LNK_ICON_FLAG       0x80        // high bit of the byte that follows a pictogram code
#define LNK_PAL_FLAG        0x80        // high bit of the byte that follows a color code
#define LNK_ICON_CODE(n)    ((char)(LNK_ICON_FLAG | (n)))
#define LNK_PAL_CODE(n)     ((char)(LNK_PAL_FLAG | (n)))

// =====================================================================================
// 6. Fonts (character cells, fixed width)
// =====================================================================================
// The position given by A is the top-left corner of the cell. The baseline is the first row
// under the letters (the descenders of g, p, q go below it), counted from the top of the cell.
// Font 0: 6 x 10, letters of 5 x 7 (53 characters x 24 lines on the screen).
// Font 1: 8 x 16. Font 3: font 1 tripled (24 x 48, baseline 39).
// Font 2: 16 x 32. Font 4: font 2 doubled (32 x 64, baseline 52).
// Characters: ASCII, French accented letters, some symbols; unknown characters are shown as '?'.

#define LNK_FONT_SMALL      0           // P value of the 6 x 10 font
#define LNK_FONT_MAX        4           // highest P value
#define LNK_FONT6_W         6
#define LNK_FONT6_H         10
#define LNK_FONT6_BASE      8
#define LNK_FONT16_W        8
#define LNK_FONT16_H        16
#define LNK_FONT16_BASE     13
#define LNK_FONT32_W        16
#define LNK_FONT32_H        32
#define LNK_FONT32_BASE     26

// =====================================================================================
// 7. Screen and colors
// =====================================================================================
// The panel takes blue in the high bits and red in the low bits (BGR order): use RGB565().

#define LNK_SCREEN_W        320
#define LNK_SCREEN_H        240

#define RGB565(r, g, b)     ((uint16_t)((((b) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((r) >> 3)))

// Palette of the color codes (section 5): same numbers and names as the WS2812 LEDs.
// Values for the screen (r, g, b), gamma-corrected from the LED values; may be retouched by eye.
#define LNK_RGB_OFF             RGB565(  0,   0,   0)
#define LNK_RGB_WHITE           RGB565(255, 255, 255)
#define LNK_RGB_RED             RGB565(255,   0,   0)
#define LNK_RGB_ORANGE_RED      RGB565(255,  85,   0)
#define LNK_RGB_ORANGE          RGB565(255, 135,   0)
#define LNK_RGB_AMBER           RGB565(255, 190,   0)
#define LNK_RGB_YELLOW          RGB565(255, 255,   0)
#define LNK_RGB_LIME            RGB565(169, 255,   0)
#define LNK_RGB_GREEN           RGB565(  0, 255,   0)
#define LNK_RGB_SPRING_GREEN    RGB565(  0, 255, 127)
#define LNK_RGB_AQUAMARINE      RGB565(  0, 255, 212)
#define LNK_RGB_CYAN            RGB565(  0, 255, 255)
#define LNK_RGB_SKY_BLUE        RGB565(  0, 169, 255)
#define LNK_RGB_AZURE           RGB565(  0,  85, 255)
#define LNK_RGB_BLUE            RGB565(  0,   0, 255)
#define LNK_RGB_VIOLET          RGB565(118,   0, 255)
#define LNK_RGB_PURPLE          RGB565(190,   0, 255)
#define LNK_RGB_MAGENTA         RGB565(255,   0, 255)
#define LNK_RGB_FUCHSIA         RGB565(255,   0, 169)
#define LNK_RGB_DEEP_PINK       RGB565(255,   0, 106)
#define LNK_RGB_SALMON          RGB565(255, 139, 139)
#define LNK_RGB_PEACH           RGB565(255, 186, 139)
#define LNK_RGB_PALE_YELLOW     RGB565(255, 245, 139)
#define LNK_RGB_PALE_LIME       RGB565(196, 255, 139)
#define LNK_RGB_MINT            RGB565(139, 255, 177)
#define LNK_RGB_PALE_CYAN       RGB565(139, 245, 255)
#define LNK_RGB_PALE_SKY        RGB565(139, 186, 255)
#define LNK_RGB_PALE_BLUE       RGB565(139, 139, 255)
#define LNK_RGB_LAVENDER        RGB565(196, 139, 255)
#define LNK_RGB_PALE_MAGENTA    RGB565(255, 139, 245)
#define LNK_RGB_PINK            RGB565(255, 139, 186)
#define LNK_RGB_WARM_WHITE      RGB565(255, 224, 188)

#define LNK_PAL_OFF              0
#define LNK_PAL_BLACK            0      // same color as LNK_PAL_OFF, for the screen
#define LNK_PAL_WHITE            1
#define LNK_PAL_RED              2
#define LNK_PAL_ORANGE_RED       3
#define LNK_PAL_ORANGE           4
#define LNK_PAL_AMBER            5
#define LNK_PAL_YELLOW           6
#define LNK_PAL_LIME             7
#define LNK_PAL_GREEN            8
#define LNK_PAL_SPRING_GREEN     9
#define LNK_PAL_AQUAMARINE      10
#define LNK_PAL_CYAN            11
#define LNK_PAL_SKY_BLUE        12
#define LNK_PAL_AZURE           13
#define LNK_PAL_BLUE            14
#define LNK_PAL_VIOLET          15
#define LNK_PAL_PURPLE          16
#define LNK_PAL_MAGENTA         17
#define LNK_PAL_FUCHSIA         18
#define LNK_PAL_DEEP_PINK       19
#define LNK_PAL_SALMON          20
#define LNK_PAL_PEACH           21
#define LNK_PAL_PALE_YELLOW     22
#define LNK_PAL_PALE_LIME       23
#define LNK_PAL_MINT            24
#define LNK_PAL_PALE_CYAN       25
#define LNK_PAL_PALE_SKY        26
#define LNK_PAL_PALE_BLUE       27
#define LNK_PAL_LAVENDER        28
#define LNK_PAL_PALE_MAGENTA    29
#define LNK_PAL_PINK            30
#define LNK_PAL_WARM_WHITE      31
#define LNK_PAL_NB              32      // may grow up to 128 (codes 0x80..0xFF)

// Initializer of the palette table, in the order of the numbers above
#define LNK_PALETTE_INIT { \
    LNK_RGB_OFF, LNK_RGB_WHITE, LNK_RGB_RED, LNK_RGB_ORANGE_RED, \
    LNK_RGB_ORANGE, LNK_RGB_AMBER, LNK_RGB_YELLOW, LNK_RGB_LIME, \
    LNK_RGB_GREEN, LNK_RGB_SPRING_GREEN, LNK_RGB_AQUAMARINE, LNK_RGB_CYAN, \
    LNK_RGB_SKY_BLUE, LNK_RGB_AZURE, LNK_RGB_BLUE, LNK_RGB_VIOLET, \
    LNK_RGB_PURPLE, LNK_RGB_MAGENTA, LNK_RGB_FUCHSIA, LNK_RGB_DEEP_PINK, \
    LNK_RGB_SALMON, LNK_RGB_PEACH, LNK_RGB_PALE_YELLOW, LNK_RGB_PALE_LIME, \
    LNK_RGB_MINT, LNK_RGB_PALE_CYAN, LNK_RGB_PALE_SKY, LNK_RGB_PALE_BLUE, \
    LNK_RGB_LAVENDER, LNK_RGB_PALE_MAGENTA, LNK_RGB_PINK, LNK_RGB_WARM_WHITE }

// Usual colors for K, C and G (values of the palette, plus grey)
#define COL_BLACK           LNK_RGB_OFF
#define COL_WHITE           LNK_RGB_WHITE
#define COL_RED             LNK_RGB_RED
#define COL_GREEN           LNK_RGB_GREEN
#define COL_BLUE            LNK_RGB_BLUE
#define COL_YELLOW          LNK_RGB_YELLOW
#define COL_CYAN            LNK_RGB_CYAN
#define COL_MAGENTA         LNK_RGB_MAGENTA
#define COL_ORANGE          LNK_RGB_ORANGE
#define COL_GREY            0x7BEF

// =====================================================================================
// 8. Error codes of the ESP32 decoder (per order; printed on the ESP32 console for now,
//    to be sent back to the sender later)
// =====================================================================================
#define DEC_OK              0
#define DEC_ERR_SHORT       (-1)        // fewer than 3 bytes received
#define DEC_ERR_TRUNC       (-2)        // n larger than the received data
#define DEC_ERR_LEN         (-3)        // n does not match the order
#define DEC_ERR_VALUE       (-4)        // invalid parameter (font number, zone, code in a text...)
#define DEC_ERR_UNKNOWN     (-5)        // unknown order letter, order skipped

#endif  // PROTOCOLE_H
