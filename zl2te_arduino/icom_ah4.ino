// This is firmware for the Hermes Lite 2 IO board designed by Jim Ahlstrom, N2ADR. It is
//   Copyright (c) 2022-2025 James C. Ahlstrom <jahlstr@gmail.com>.
//   It is licensed under the MIT license. See MIT.txt.
// Additional documentation added in May, 2025 by Graeme, ZL2TE.
// N2ADR fixed a bug in the tuning error pulse detection May, 2025.

// This implements an Icom AH-4 antenna tuner. There is a run once routine to test if an Icom AH4 tuner is
// actually connected and responding.
// The radio starts a tune by writing 1 or 2 to REG_ANTENNA_TUNER.
// The radio monitors progress by reading the register REG_ANTENNA_TUNER.
// The host can request confirmation of a connected tuner by writing 0x03 to REG_ANTENNA_TUNER.
// Write 1 for a tune request, 2 to select bypass mode. Other tuners may have additional low numbered requests.
// As tuning progresses, reading the register will show advancing numbers indicating progress.
// These register values are fixed:
//    Zero indicates a successful completion.
//    0xEE is a command from the AH-4 to send RF to the tuner. Stop RF when the 0xEE ends.
//    Numbers 0xF0 and higher indicate a failure.

// For AH-4 documentation see:	https://hamoperator.com/HF/AH-4_Design_and_Operation.pdf.

enum PresenceState {
    PRESENCE_SETTLING,
    PRESENCE_IDLE,
    PRESENCE_WAIT_LOW,
    PRESENCE_WAIT_HIGH,
    PRESENCE_INITIAL_BYPASS,
    PRESENCE_INITIAL_BYPASS_WAIT,
};

void IcomAh4(uint8_t AH4_START, uint8_t AH4_KEY)
{
	uint8_t reg;
	static int settled = 0;
	static uint32_t timetaken = 0;
	static uint32_t key_start_time = 0;
	static uint8_t state_antenna_tuner = 0;
	static uint8_t settling_time = 100;	// Give the tuner time to boot up
	static PresenceState presence_state = PRESENCE_SETTLING;
	static absolute_time_t tuner_time0 = get_absolute_time ();	// Start timer.;

	// Test to see if the tuner is present and responding. This is a non blocking routine done on fpower up.
	if (tuner_present == 0xFF) { // Was declared as extern uint8_t
		switch (presence_state) {
			case PRESENCE_SETTLING:
				// We give the Tuner hardware a chance to settle.
				settled = absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000;
				if (settled >= settling_time) {
					Serial.print("Tuner settled time = "); Serial.println(settled);
					presence_state = PRESENCE_IDLE;
				}
				break;

			case PRESENCE_IDLE:  // We havenot performed any testing for tuner presence yet
  	    tuner_time0 = get_absolute_time ();	// Start timer.
  	    gpio_put(AH4_START, 1);			    // Assert START to begin a psuedo tune cycle
				Serial.println("Start has been asserted");
				presence_state = PRESENCE_WAIT_LOW;
				break;

			case PRESENCE_WAIT_LOW: // We have asserted the START line and are waiting for KEY to go low
	      // If an AH4 tuner is present it will pull KEY low after setting its microprocessor (approx. 300 mS)
	      if (gpio_get(AH4_KEY) == 0) {
					timetaken = absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 10000;
					Serial.print("At case PRESENCE_WAIT_LOW:, KEY low at "); Serial.println(timetaken);
					tuner_time0 = get_absolute_time ();	// Restart timer in case KEY never goes high.
					key_start_time = timetaken;	// Save the time it took for Key to go LOW
					presence_state = PRESENCE_WAIT_HIGH;
				}
				else {
					timetaken = absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 10000;
					if (timetaken >= 400) {	
						Serial.print("At case PRESENCE_WAIT_LOW: and timed out at, "); Serial.println(timetaken);
						// We have timed out with no response from the tuner (KEY remained high)
						gpio_put(AH4_START, 0);			// Abort, assume no tuner present
						tuner_present = 0;
						key_start_time = timetaken;	// Save the time it took for Key to go LOW
						tuner_time0 = get_absolute_time ();	// Restart timer DEBUG: Don't need this
						presence_state = PRESENCE_IDLE;
					}
				}
				break;

			case PRESENCE_WAIT_HIGH: // Waiting for the tuner to finish and return to quiescent state
	     	if (gpio_get(AH4_KEY) == 1) {
    	     	timetaken = absolute_time_diff_us(
       	     	 tuner_time0, get_absolute_time()) / 10000;

  	       	    Serial.print("At case PRESENCE_WAIT_HIGH: Tuner returned to quiescent");
  	     	    Serial.println(timetaken + key_start_time);

  	     	    gpio_put(AH4_START, 0);
  	     	    tuner_time0 = get_absolute_time();
  	     	    presence_state = PRESENCE_INITIAL_BYPASS;
	     	}
	     	else if (absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000 >= 5000) {
					// We have timed out with no response from the tuner (START remained low)
					timetaken = absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 10000;
					Serial.print("At case PRESENCE_WAIT_HIGH: We have timed out");
					Serial.println(timetaken + key_start_time);
					gpio_put(AH4_START, 0);			// Abort
					tuner_present = 0;					// Indicate no tuner present
					presence_state = PRESENCE_IDLE;
				}
				break;
            case PRESENCE_INITIAL_BYPASS:
                gpio_put(AH4_START, 1);
                Serial.println("Initial tuner bypass started");

                // Start timing the bypass pulse.
                tuner_time0 = get_absolute_time();

                // Wait for the next iteration to complete the pulse.
                presence_state = PRESENCE_INITIAL_BYPASS_WAIT;
                break;

            case PRESENCE_INITIAL_BYPASS_WAIT:
                if (absolute_time_diff_us(
                        tuner_time0, get_absolute_time()) / 1000 >= 70) {

                    gpio_put(AH4_START, 0);
                    tuner_present = 1;
                    presence_state = PRESENCE_IDLE;

                    Serial.println("Initial tuner bypass completed");
                }
                break;
		}	// End of switch statement
		gpio_set_dir(GPIO05_OD1, GPIO_IN);	// Set CN8 back to open collector to stop TX inhibit
		return;
	} /////////////////// End of discovery process /////////////////////////

	// Timeout safety:
	// Ensure the tuner does not remain in an active state indefinitely.
	// If the tuner has been in any active state for 4000 ms (4 seconds), abort.
	if (state_antenna_tuner && absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000 >= 4000) {
		gpio_put(AH4_START, 0);			// Deassert START signal to abort
		state_antenna_tuner = 0;		// Reset state machine
		Registers[REG_ANTENNA_TUNER] = 0xFD;	// Indicate timeout failure to host
	}
	switch (state_antenna_tuner) {

	case 0:		// Check the I2C register. 1 is start tuning, 2 is bypass mode 3 is check tuner presence.
			// This state acts as the resting/default state for the state machine.
			// It waits for the host to write a control value to REG_ANTENNA_TUNER.
		reg = Registers[REG_ANTENNA_TUNER];
		if (reg == 1 || reg == 2 || reg == 3) {			// The user wrote 1, 2 or 3. Otherwise do nothing.
			state_antenna_tuner = reg;		// Go to state 1, 2 or 3.
			tuner_time0 = get_absolute_time ();	// Start timer.
		}
		break;
	case 1:		// The user wrote 1. Starting state for tuning.
		if (gpio_get(AH4_KEY) == 0) {			// There is no connection to KEY
			state_antenna_tuner = 0;		// Abort and return to idle
			Registers[REG_ANTENNA_TUNER] = 0xFA;	// Indicate failure (KEY not high)
		}
		else {
			gpio_put(AH4_START, 1);					// Assert START to begin tuning
			state_antenna_tuner = 5;				// Go to KEY-low waiting state
			Registers[REG_ANTENNA_TUNER] = state_antenna_tuner;	// Notify host
		}
		break;
	case 2:		// The user wrote 2. Starting state for bypass mode.
		gpio_put(AH4_START, 1);					// Begin bypass pulse
		state_antenna_tuner = 4;				// Go to pulse delay state
		Registers[REG_ANTENNA_TUNER] = state_antenna_tuner;	// Inform host
		break;
  case 3:		// Interrogate for present or absent tuner
		// Registers[REG_FAULT] is initalised to 0 on board reset
		// Registers[REG_FAULT] = 0x01 if tuner_present = 1.
		// Registers[REG_FAULT] = 0x02 if tuner_present = 0.
    if (tuner_present) {
      Registers[REG_FAULT] = 0x01;
    }
    else {
      Registers[REG_FAULT] = 0x02;
		}
		state_antenna_tuner = 0;
		Registers[REG_ANTENNA_TUNER] = 0;
    break;
	case 4:		// Bypass mode: Timer for 70 milliseconds
		if (absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000 >= 70) {
			gpio_put(AH4_START, 0);			// Complete the bypass pulse
			state_antenna_tuner = 0;		// Return to idle
			Registers[REG_ANTENNA_TUNER] = 0;	// Report success to host
		}
		break;
	case 5:		// Tuning: wait up to 600 milliseconds for KEY to go low.
			// The AH-4 pulls KEY low when ready for RF input.
			// If it doesn't happen within 600 ms, assume failure.
		if (gpio_get(AH4_KEY) == 0) {
			state_antenna_tuner = 6;		// Proceed to RF delay state
			Registers[REG_ANTENNA_TUNER] = 0xEE;	// Instruct host to begin CW Tx with 5 to 15 watts power
			tuner_time0 = get_absolute_time ();	// Reset timer
		}
		else if (absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000 >= 600) {
			gpio_put(AH4_START, 0);			// Abort
			state_antenna_tuner = 0;
			Registers[REG_ANTENNA_TUNER] = 0xFB;	// Report timeout with no KEY received
		}
		break;
	case 6:		// Tuning:  remove START 250 milliseconds after KEY
		if (absolute_time_diff_us(tuner_time0, get_absolute_time ()) / 1000 >= 250) {
			gpio_put(AH4_START, 0);		// Now safe to release START
			state_antenna_tuner = 7;	// Proceed to final KEY-high wait
		}
		break;
	case 7:		// Tuning: Wait for KEY to go high
		if (gpio_get(AH4_KEY)) {	// The AH-4 pulls KEY high when tuning is complete.
			state_antenna_tuner = 8;				// Ready for error-check delay
			Registers[REG_ANTENNA_TUNER] = state_antenna_tuner;	// Radio should stop CW Tx
			gpio_set_dir(GPIO05_OD1, GPIO_OUT); 	// Switches CN8 low to stop TX on piHPSDR
			tuner_time0 = get_absolute_time ();			// Start 60 ms error window
		}
		break;
	case 8:		// After tuning wait to see if the AH-4 pulses the KEY low to indicate failure.
			// The KEY goes high after tuning. If the AH-4 was unable to achieve tuning it
			// waits for 20 ms and then changes the KEY low for 200 ms, and then changes it to high.
			// Waiting 60 ms after KEY goes high after tuning provides a confirmation read
			// during the possible error pulse window.
		if (absolute_time_diff_us(tuner_time0, get_absolute_time()) / 1000 >= 60) {
			state_antenna_tuner = 0;                 // Return to idle
			if (gpio_get(AH4_KEY) == 0)
				Registers[REG_ANTENNA_TUNER] = 0xFC; // Detected error pulse
			else
				Registers[REG_ANTENNA_TUNER] = 0;    // Success
			gpio_set_dir(GPIO05_OD1, GPIO_IN);	// Set CN8 back to open collector to stop TX on piHPSDR
		}
		break;
	}
}
