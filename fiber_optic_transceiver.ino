/*
  ============================================================================
  Bi-Directional Fiber Optic Communication Sketch — Arduino UNO
  ============================================================================
  This single sketch is uploaded UNCHANGED to both UNOs in the link. Each
  UNO can both transmit and receive using the same code, but the two
  functions are mutually exclusive at any given moment (see "State
  Management" below).

  HARDWARE:
    - LED_TX_PIN  -> LED shining into one end of a fiber optic cable (TX)
    - RX_PIN      -> Phototransistor/photodiode reading the other fiber's
                      light output (RX). Assumed to produce a clean digital
                      HIGH/LOW (add a comparator circuit if using a raw
                      phototransistor with analog output).
    - BUTTON_PIN  -> Pushbutton wired with an external PULL-DOWN resistor,
                      so the pin reads LOW when unpressed and HIGH when
                      pressed.

  PROTOCOL OVERVIEW:
    1. PREAMBLE: A fixed run of alternating 1/0 bits (LED ON/OFF) sent
       before any real data. This lets the receiver's polling loop lock
       onto the sender's bit timing (its "clock") before it has to
       distinguish a meaningful 0-bit (LED OFF) from the idle no-signal
       state (which also looks like LED OFF).
    2. SYNC MARKER: Two consecutive 1-bits immediately after the preamble.
       This pattern can never occur naturally during a strictly alternating
       1,0,1,0... preamble, so its appearance unambiguously tells the
       receiver "real data starts on the very next bit."
    3. DATA: The message, sent one character at a time, 8 bits per
       character, most-significant-bit first.
    4. TERMINATOR: A newline character ('\n') sent as the final "byte."
       When the receiver decodes a byte equal to '\n', it stops collecting
       bits and reconstructs the string from its buffer.

  STATE MANAGEMENT / LOCKOUT:
    The UNO is always in exactly one of three states:
      STATE_IDLE        - default state, passively watching RX_PIN for the
                           start of an incoming preamble.
      STATE_RECEIVING    - actively sampling/decoding an incoming message.
      STATE_TRANSMITTING - actively sending a message (button press or
                           auto-acknowledgment).
    Because Arduino sketches are single-threaded and this implementation
    uses blocking delay()-based timing for both TX and RX, transmit and
    receive can never truly happen "at the same time" — but we still track
    currentState explicitly (rather than relying on that as an implicit
    side effect) so the logic is self-documenting and easy to extend later
    (e.g., if you migrate to interrupt/timer-based I/O, you'll already have
    the lockout flag in place).

  MAIN LOOP ORDER (as specified):
    1. Check whether a just-received message matches the predetermined
       expected string ("FIRE") -> if so, transmit the acknowledgment
       message ("Turning on SCR").
    2. Check whether the button has been pressed -> if so, prompt the user
       over Serial for the message to send, then transmit it.
    3. Otherwise, remain in the idle receiving state, listening for the
       next incoming transmission.

  ACKNOWLEDGMENT HANDLING:
    - If the decoded message equals EXPECTED_MESSAGE ("FIRE"), this UNO
      replies with ACK_MESSAGE ("Turning on SCR").
    - If the decoded message equals ACK_MESSAGE itself (i.e., this UNO is
      the one that sent "FIRE" and is now receiving the acknowledgment
      back), it prints the acknowledgment to the Serial Monitor and then
      returns to the idle listening state without triggering any further
      reply (preventing an infinite back-and-forth).
  ============================================================================
*/

#include <string.h>

// ---------------------------------------------------------------------------
// PIN ASSIGNMENTS
// ---------------------------------------------------------------------------
const uint8_t LED_TX_PIN = 9;   // Output: drives the transmit LED
const uint8_t RX_PIN     = 2;   // Input:  reads the receive phototransistor
const uint8_t BUTTON_PIN = 4;   // Input:  pushbutton (external pull-down)

// ---------------------------------------------------------------------------
// SERIAL / DEBUG CONFIG
// ---------------------------------------------------------------------------
const long SERIAL_BAUD_RATE = 9600;

// ---------------------------------------------------------------------------
// TIMING CONSTANTS  --  *** TUNE THESE FOR YOUR REAL HARDWARE ***
// ---------------------------------------------------------------------------
// BIT_DURATION_MS is how long the LED stays ON or OFF to represent a single
// bit. It must be long enough for the phototransistor's response time and
// for digitalRead() polling overhead, but short enough to keep messages
// snappy. Start conservative (e.g., 20-50ms) and shorten once the link is
// verified reliable.
const unsigned int BIT_DURATION_MS = 20;

// Number of alternating bits sent before the sync marker. More bits give
// the receiver's timing loop a more reliable lock, at the cost of a longer
// preamble. 8-12 is a reasonable starting range.
const uint8_t PREAMBLE_BIT_COUNT = 10;

// Simple software debounce time for the pushbutton.
const unsigned int BUTTON_DEBOUNCE_MS = 25;

// ---------------------------------------------------------------------------
// MESSAGE CONFIG
// ---------------------------------------------------------------------------
const uint8_t MAX_MESSAGE_LENGTH = 32; // includes room for the null terminator

// Outgoing messages are not hard-coded: when the button is pressed, the
// user is prompted over Serial to type the message to send (see
// promptForOutgoingMessage() below).
const char EXPECTED_MESSAGE[] = "FIRE";           // string we auto-acknowledge
const char ACK_MESSAGE[]      = "Turning on SCR"; // response sent upon a match

// ---------------------------------------------------------------------------
// STATE MANAGEMENT
// ---------------------------------------------------------------------------
enum DeviceState {
  STATE_IDLE,
  STATE_RECEIVING,
  STATE_TRANSMITTING
};
DeviceState currentState = STATE_IDLE;

// Buffer holding the most recently decoded incoming message, and a flag
// the main loop uses to know a new message is waiting to be checked
// against EXPECTED_MESSAGE.
char lastReceivedMessage[MAX_MESSAGE_LENGTH] = "";
bool newMessageAvailable = false;

// ---------------------------------------------------------------------------
// SETUP
// ---------------------------------------------------------------------------
void setup() {
  pinMode(LED_TX_PIN, OUTPUT);
  digitalWrite(LED_TX_PIN, LOW); // LED off = idle/no-signal state

  pinMode(RX_PIN, INPUT); // external circuit provides the pull-down/up as needed
  pinMode(BUTTON_PIN, INPUT); // external pull-down resistor already wired

  Serial.begin(SERIAL_BAUD_RATE);
  Serial.println(F("Fiber optic transceiver ready. Idle/listening..."));
}

// ---------------------------------------------------------------------------
// MAIN LOOP
// Executes the three checks, in order, every pass:
//   1. Matching received message -> send acknowledgment
//   2. Button press               -> send outgoing message
//   3. Otherwise                  -> stay idle and listen
// ---------------------------------------------------------------------------
void loop() {

  // === CHECK 1: Did we just decode a message that matches EXPECTED_MESSAGE? ===
  if (newMessageAvailable) {
    newMessageAvailable = false; // consume the flag so we don't re-trigger

    if (strcmp(lastReceivedMessage, EXPECTED_MESSAGE) == 0) {
      Serial.println(F("Received message matches expected string. Sending ACK..."));
      transmitMessage(ACK_MESSAGE);
    } else {
      Serial.println(F("Received message did not match expected string. No reply sent."));
    }

    return; // restart loop() from the top on the next pass
  }

  // === CHECK 2: Has the button been pressed to initiate an outgoing message? ===
  if (digitalRead(BUTTON_PIN) == HIGH) {
    delay(BUTTON_DEBOUNCE_MS); // debounce: ignore electrical noise/bounce

    if (digitalRead(BUTTON_PIN) == HIGH) { // confirm it's still pressed
      // Ask the operator what to send instead of using a fixed string.
      String userMessage = promptForOutgoingMessage();

      char outgoingBuffer[MAX_MESSAGE_LENGTH];
      userMessage.toCharArray(outgoingBuffer, MAX_MESSAGE_LENGTH);

      transmitMessage(outgoingBuffer);

      // Hold here until the button is released so a single press can't be
      // re-read as multiple presses once we return to the loop.
      while (digitalRead(BUTTON_PIN) == HIGH) {
        // waiting for release
      }
    }

    return;
  }

  // === CHECK 3 (fallback): Remain idle and listen for an incoming preamble ===
  listenForMessage();
}

// ---------------------------------------------------------------------------
// TRANSMIT PATH
// ---------------------------------------------------------------------------

// Prompts the user over Serial for the message to send, then blocks until
// a full line of text has been typed and terminated with Enter (\n or
// \r\n, depending on the Serial Monitor's line-ending setting). Returns
// the typed message as a String, trimmed of its line-ending character(s).
String promptForOutgoingMessage() {
  Serial.println(F("Enter message to send, then press Enter:"));

  // Discard any stray bytes already sitting in the input buffer (e.g.,
  // leftover line-ending characters from a previous entry) so they don't
  // get misread as the start of this new message.
  while (Serial.available() > 0) {
    Serial.read();
  }

  String input = "";
  while (true) {
    if (Serial.available() > 0) {
      char c = Serial.read();

      if (c == '\n' || c == '\r') {
        if (input.length() > 0) {
          break; // a full line has been entered
        }
        continue; // ignore a stray leading line-ending character
      }

      if (input.length() < (MAX_MESSAGE_LENGTH - 1)) {
        input += c; // guard against overflowing our fixed-size buffer
      }
    }
  }

  Serial.print(F("Message to send: "));
  Serial.println(input);

  return input;
}

// Sends a single bit as an LED pulse of BIT_DURATION_MS: ON = 1, OFF = 0.
void sendBit(bool bitValue) {
  digitalWrite(LED_TX_PIN, bitValue ? HIGH : LOW);
  delay(BIT_DURATION_MS);
}

// Sends one character as 8 bits, most-significant-bit first.
void sendByte(char c) {
  for (int8_t i = 7; i >= 0; i--) {
    bool bitValue = (c >> i) & 0x01;
    sendBit(bitValue);
  }
}

// Sends the alternating-bit preamble followed by the two-consecutive-ones
// sync marker, so the receiver can lock its timing before real data starts.
void sendPreamble() {
  for (uint8_t i = 0; i < PREAMBLE_BIT_COUNT; i++) {
    bool bitValue = (i % 2 == 0); // 1,0,1,0,...
    sendBit(bitValue);
  }

  // Sync marker: breaks the alternating pattern on purpose so the
  // receiver knows the preamble has ended and data begins next.
  sendBit(1);
  sendBit(1);
}

// Transmits a full null-terminated string: preamble -> data bytes ->
// newline terminator. Locks out receiving for the duration of the send.
void transmitMessage(const char *message) {
  currentState = STATE_TRANSMITTING; // enforce lockout: we are not receiving right now

  Serial.print(F("Transmitting: "));
  Serial.println(message);

  sendPreamble();

  uint8_t len = strlen(message);
  for (uint8_t i = 0; i < len; i++) {
    sendByte(message[i]);
  }
  sendByte('\n'); // terminator tells the receiver the message is complete

  digitalWrite(LED_TX_PIN, LOW); // make sure the LED is off once finished

  currentState = STATE_IDLE; // transmission done; safe to listen again
}

// ---------------------------------------------------------------------------
// RECEIVE PATH
// ---------------------------------------------------------------------------

// Called every idle loop() pass. Cheaply checks whether the line has gone
// HIGH (the first bit of a potential preamble). If so, attempts to fully
// synchronize and receive a message; otherwise returns immediately so the
// loop can keep polling the button and message-match checks too.
void listenForMessage() {
  if (digitalRead(RX_PIN) != HIGH) {
    return; // no signal detected yet, stay idle
  }

  currentState = STATE_RECEIVING; // lock out transmitting while we handle this

  if (waitForPreamble()) {
    String decoded = receiveDataBits();
    decoded.toCharArray(lastReceivedMessage, MAX_MESSAGE_LENGTH);

    if (strcmp(lastReceivedMessage, ACK_MESSAGE) == 0) {
      // This is the acknowledgment reply itself (e.g., we sent "FIRE" and
      // this is "Turning on SCR" coming back). Print it to confirm receipt,
      // then return to listening without triggering any further reply.
      Serial.print(F("Acknowledgment received: "));
      Serial.println(lastReceivedMessage);

      newMessageAvailable = false;
    } else {
      Serial.print(F("Received message: "));
      Serial.println(lastReceivedMessage);

      newMessageAvailable = true; // let loop() know to check it for a match
    }
  } else {
    Serial.println(F("False trigger: preamble sync failed, ignoring."));
  }

  currentState = STATE_IDLE; // done handling this transmission, go back to listening
}

// Confirms the alternating preamble pattern and sync marker. Assumes the
// caller already detected the RX line going HIGH (the first preamble bit).
// Returns true if a valid preamble + sync marker was found, meaning the
// bit clock is now aligned and real data begins on the very next bit.
bool waitForPreamble() {
  // Move to the middle of the first bit period for a more reliable sample
  // point on subsequent reads (avoids sampling right at a transition edge).
  delay(BIT_DURATION_MS / 2);

  bool previousBit = HIGH; // the edge that triggered listenForMessage()

  // Confirm the remaining preamble bits strictly alternate.
  for (uint8_t i = 1; i < PREAMBLE_BIT_COUNT; i++) {
    delay(BIT_DURATION_MS);
    bool bitValue = digitalRead(RX_PIN);

    if (bitValue == previousBit) {
      return false; // pattern broken -- this wasn't a real preamble
    }
    previousBit = bitValue;
  }

  // Look for the two-consecutive-ones sync marker.
  delay(BIT_DURATION_MS);
  bool syncBitOne = digitalRead(RX_PIN);
  delay(BIT_DURATION_MS);
  bool syncBitTwo = digitalRead(RX_PIN);

  return (syncBitOne == HIGH && syncBitTwo == HIGH);
}

// Samples 8 bits at BIT_DURATION_MS intervals and assembles them,
// most-significant-bit first, into a single received character.
char receiveByte() {
  uint8_t value = 0;

  for (uint8_t i = 0; i < 8; i++) {
    delay(BIT_DURATION_MS);
    bool bitValue = digitalRead(RX_PIN);
    value = (value << 1) | (bitValue ? 1 : 0);
  }

  return (char)value;
}

// Repeatedly decodes bytes until the newline terminator is received (or the
// buffer limit is reached as a safety net), returning the assembled string.
String receiveDataBits() {
  String result = "";

  while (result.length() < (MAX_MESSAGE_LENGTH - 1)) {
    char decodedChar = receiveByte();

    if (decodedChar == '\n') {
      break; // terminator reached, message is complete
    }
    result += decodedChar;
  }

  return result;
}
