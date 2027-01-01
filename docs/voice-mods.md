# Voice mods

A voice mod is a fighter's sound bank (`.ssm`). There are two ways to have one:

- **A fighter's voice**: the bank on its own, for every costume. It needs no skin. Import the `.ssm`, or
  the ZIP a site such as Nucleus serves, with **Mods > Import / Refresh**; it is added and selected, and a
  restart applies it. **Mods > Fighter voices** lists the voices of each fighter; **Vanilla** there gives
  the game's own back.
- **A skin's voice**: one zip per mod, where the costume, its pictures and the fighter's sounds travel
  together, and the sounds are heard only while that skin is the one worn.

A skin's own voice comes before the fighter's. Both engines use the same catalog code
(`port/runtime/host/cosmetic_mods.cpp`) and the same rules.

## How the game keeps fighter sounds

- `audio/us/<bank>.ssm` (English) and `audio/<bank>.ssm` (Japanese) hold the samples of one
  fighter: `fox.ssm`, `falco.ssm`, `captain.ssm`, `mars.ssm` (Marth), `emblem.ssm` (Roy), `zs.ssm`
  (Zelda and Sheik), `ice.ssm` (both Ice Climbers), and so on. 25 fighter banks.
- `smash2.sem` is the table of sound effects. Each one plays a sound of a bank by number. A voice
  mod never replaces it.
- A bank file is: four big-endian words (size of the sound table, size of the sample data, number
  of sounds, id of the first sound), the sound table (per sound: channel count, sample rate, then
  0x40 bytes per channel with the ADPCM addresses and coefficients), padding to 32 bytes, the
  ADPCM samples. The English and Japanese banks of one fighter differ (Fox: 50 sounds from id 516,
  or 54 from id 519).
- The game reads a bank in three reads (0x20 bytes, the sound table, the samples) and keeps it in
  audio memory across matches. It budgets each bank's samples from a fixed table
  (`fox.ssm`: 573,216 bytes).

## What a mod zip may contain

| File | Meaning |
|---|---|
| one or more costume files (`.dat`, `.usd`) | the skin, one per costume slot; the file itself says which slot |
| `*.png` | portrait (`csp`, `portrait` in the name) and stock icon (`stock` in the name) |
| one `*.ssm` | the fighter's replacement sound bank; any file name. Without a costume file, several: one or more per fighter |
| `mod.json` (optional) | `{"name": "Wolf", "slot": "Fox Green", "voice": "sounds/wolf.ssm"}` |

- `name` is the skin's display name. `slot` (a costume by fighter and color, or by file code
  `PlFxGr`) is only needed when the zip has no costume file. `voice` picks one bank when the zip
  holds several. With a costume file in the zip, the costume file decides the slot.
- A zip with several costumes of one fighter and one bank gives every one of them the bank.
- A bank without a costume file (`.ssm`, or a zip with only banks, or with effects or a stage) is its
  fighter's voice. It goes to one skin instead when `slot` in `mod.json` says its costume, or when the
  file name does (`Fox Green.ssm`) and a skin of that costume is installed.
- A zip with several banks and no costume adds each as the voice of its own fighter. The first of each
  fighter is selected; one that does not fit is left out, and the message says why. With a costume in the
  zip, several banks need `voice` in `mod.json`.
- The bank is recognised by its own header (sound count and first id), not by its name.

## Validation (import, and again at every launch against the disc)

A bank is refused, with the reason, unless all of these hold:

1. The header is consistent: the sound table ends where the header says, the samples are inside
   the file, every sound has 1 or 2 channels, every channel is ADPCM, and each start, loop and end
   address lies inside the sample data.
2. It has the same number of sounds and the same first sound id as the game's bank (English or
   Japanese), so every sound number keeps meaning the same thing.
3. Its sounds have no more channels in all than the game's, so the bank takes no more room in the
   audio heap. The loader reads each sound's channels from the bank itself, so a stereo sound can be
   remade in mono (the Bowser bank that made this rule has six of them).
4. Its sample data is no larger than the room the game reserves for that bank.
5. For a skin's voice, the bank belongs to the skin's fighter.

At launch each bank is compared with the disc's own files. It replaces the language file it fits
(usually one of the two) and the other language keeps the disc's sounds, with one log line.

## How a fighter's voice is kept

- Catalog: an entry of kind `fighter_voice`, its file in `CosmeticMods/assets/<id>/`. Its slot is the bank
  file and its language: `koopa.ssm#voice`, or `koopa.ssm#voice-jp` for a Japanese bank, which is a
  choice of its own (shown as `Bowser (Japanese)`).
- The chosen voice is served from the first read of the launch, and at each match load for every costume
  whose skin brings no bank. A choice made while the game runs waits for a restart.

## How a bank is tied to a skin

- Catalog: the skin's record gets a `voice` entry (`stored_path`, `sha256`, `source_member`,
  `bank`); the file is `CosmeticMods/assets/<skin id>/companions/voice.ssm`. An older build
  ignores the entry and still lists the skin.
- The bank is served in place of the disc file through the same file override path as the
  costume (`apply_to_fst` and `read`). The file table carries one length for the bank file for the
  whole session (the longest of the disc's and the installed banks, the rest padded), so its entry
  never moves.
- The choice is made when a match is about to load, from the fighters of that match: for each
  port, the skin selected for that fighter's costume slot. The Ice Climbers also count Nana's
  skin, and Zelda and Sheik each other's of the same color.
- Changing the skin on the character select screen with L / R needs nothing more: the next
  match load reads the selection again.

## Two costumes of one fighter with different voices

The game loads one bank per fighter, so two Foxes cannot have two voices. Rule: **the lowest
port that plays the fighter decides the bank**, also when its choice is the fighter's voice or the
game's own sounds.
Every other port whose skin asks for something else gets one log line
(`cosmetics: voice: port 3's ... is not used: port 1 decides fox.ssm`). The rule depends only on
the match's ports and the saved selection, so it gives the same result every time.

## When a changed bank takes effect

Only at a match load, never during a match. Each engine tells the catalog the fighters of the
match that is about to load (`plan_match_voices`); the catalog swaps the served banks and names
the ones whose content changed. The engine drops those from the game's audio memory (the game's
own `HSD_SynthSFXGroupDataRemove`, then the bank is marked not loaded), and the game's loader reads
them again in that same load.

- Static Recomp: hooks on the three fight scene entries (VS, Sudden Death, Training) read the
  ports from the match's start data (`port/runtime/hle/hle_pad.cpp`).
- Source Port: `lbAudioAx_8002785C` asks the host with command `0xFA` before it requests the banks
  (`lb/lbaudio_ax.c`, `port/app/source_host.cpp`).
- A load already in flight is cancelled and repeated by the game's loader itself (it does that at
  every request), so a bank is never half one voice and half another.
- Screens that play fighter sounds without a fight (Sound Test, trophies) use the last match's
  choice; before the first match, the fighter's voice.

## Online and replays

Sound data only. The game asks for the same sounds at the same frames; only the samples served
differ, and sounds are not part of the rollback checksum. Voice banks therefore stay on online
and in replays, on both engines, and nothing is sent to the other player. One exception follows
the skin: a skin that is shown as the standard costume online (its skeleton differs) has the standard
costume's voice: the fighter's chosen one, or the game's own.

## Mods tab and command line

- **Fighter voices** has one list per fighter with an imported voice: Vanilla and each voice by name. The
  name is the `name` of `mod.json`, else the file's; `koopa.ssm` and `files.zip` are listed as
  "Bowser voice import". On the command line its slot is `koopa.ssm#voice`.
- A skin with a bank is listed as `name (voice)`, with a `Voice: fox.ssm` line and a
  `Remove voice` button under its details.
- `--import-cosmetic <zip or .ssm>` imports, `--cosmetic-status` prints `| voice fox.ssm` on the
  skin's line.
