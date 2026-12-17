# Joined moves on the Pico, one core (2026-12-01)

Motor firmware, code in RAM, 10 us limit unless noted, driver off. **No motor has run with
this.** `tests/joined_test.py` passes, and so does `hardware_test.py` for single moves.

## Short lines take as long as one long move

| 40,000 steps, 50,000/s^2 | As one move | Moves of 400 | 80 | 16 | 8 |
|---|---:|---:|---:|---:|---:|
| 10,000 steps/s | 4.1955 s | 4.1955 s | 4.1955 s | 4.1955 s | 4.1955 s |
| 20,000 steps/s | 2.3955 s | 2.3955 s | 2.3955 s | 2.4051 s | not tested |

**Look-ahead only sees 256 moves.** At 20,000 steps/s it needs 4,000 steps to brake, or 250
moves of 16. If USB is even slightly late, there isn't room to reach full speed, so it ran
0.4% slower. It was still one continuous segment.

## CPU and Stop

CPU is time inside motion code (40,000 steps, 10,000 steps/s). It doesn't include USB.

| Moves of | Packets | CPU | Longest refill |
|---|---:|---:|---:|
| 40,000 | 520 | 0.53% | 172 us |
| 80 | 520 | 0.54% | 137 us |
| 16 | 522 | 1.09% | 144 us |
| 8 | 522 | 1.79% | 164 us |

**Stop starts braking after about 8 ms** (longest 13 ms). That was at 20,000 steps/s, with
one very long move or moves of 400, and 20 or 100 ms queues (8 tries each). It includes USB
delay and the 1 ms checks for the end of the move.

## Tests

- **PC simulation (`tests/path_test.cpp`):** 1,500 random runs and 6,000 stops. Moves
  arrive at different rates, and in 120 runs they arrived too late to keep going. 5,887
  stops cut the job short. It checks the output alone: step positions, acceleration, gaps
  at reversals and stops, and that output never runs dry.
- **On the Pico:** bad commands refused, five sets of 200 random moves up to 150,000
  steps/s, 2,500 moves sent live, waiting for late moves, 120 stops, 40 aborts and two
  disconnects. Each job is a known list of moves, so the pulse count gives the right
  position, even after Stop or Abort. The real DIR pin is also checked for single moves
  after joined ones.
- **Not tested:** a motor, pulse shape, real step times, DIR timing, forced underruns, or
  actually unplugging USB (the disconnect tests only stop sending commands).

## Bugs the tests found, all fixed

1. **Stop could have stopped the motor dead at about 7,900 steps/s** if the whole job had
   been packed but not sent. It took back the packets that slow down, but didn't rewind.
2. If nothing was queued, Stop could have missed motion still in look-ahead. This was
   found by reading the code, then given its own test.
3. **Look-ahead was up to 10 us off at reversals.** It worked out `dx * (1 / length)`, which
   can be 0.99999994 instead of 1. After thousands of steps, that moved the last steps
   before a stop. The worst error across 44,378 reversals is now 0.001 us. The earlier
   accuracy test missed this because it didn't join moves.
