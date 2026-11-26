"""Emit an apply_patch diff; never write KiCad source directly or run hardware."""
import difflib
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / '_review_ui_controls'))
from inspect_schematic import nodes

PROJECT = Path('PCB/AMR_Power_Safety_A/AMR_Power_Safety_A')
START_NAMES = {'DRIVE_ENABLE_REQ_POS', 'ARM_ENABLE_REQ_POS'}

def remove_uuid(source, uuid):
    matches = [n for n in nodes(source) if f'(uuid "{uuid}")' in n]
    assert len(matches) == 1, (uuid, len(matches))
    return source.replace('\t' + matches[0] + '\n', '', 1)

def replace_note(source, uuid, message):
    old = next(n for n in nodes(source) if n.startswith('(text ') and f'(uuid "{uuid}")' in n)
    new = re.sub(r'^\(text "(?:\\.|[^"\\])*"', lambda _: '(text ' + json.dumps(message), old)
    return source.replace(old, new, 1)

def insert_before_symbols(source, additions):
    index = source.index('\t(symbol\n', source.index('\t(lib_symbols'))
    return source[:index] + additions + source[index:]

def wire(a, b, uuid):
    return f'\t(wire (pts (xy {a}) (xy {b})) (stroke (width 0) (type default)) (uuid "{uuid}"))\n'

def no_connect(at, uuid):
    return f'\t(no_connect (at {at}) (uuid "{uuid}"))\n'

def patch_file(name, transform):
    path = PROJECT / name
    old = path.read_text(encoding='utf-8')
    new = transform(old)
    assert new != old, name
    list(nodes(new))
    uuids = re.findall(r'\(uuid "([^"]+)"', new)
    assert len(uuids) == len(set(uuids)), name
    diff = list(difflib.unified_diff(old.splitlines(), new.splitlines(), n=3))[2:]
    print('*** Update File: ' + path.as_posix())
    for line in diff:
        print('@@' if line.startswith('@@') else line)

def drive(source):
    for uuid in [
        'f378dd52-5209-48d4-8d38-c9fe8c18eb47', # K4 auxiliary self-hold
        'ecb4d9dc-37db-40c6-9d67-ad54a254b7fb',
        '7ffcfc53-d70c-4ee3-ba29-b0315a97523c',
        'dace408f-563e-4285-a01b-cd7ad688a311',
        'f08b31f0-cce4-43f7-97ac-7abb1ae11ba3',
        '5aabb968-8207-48ff-991f-85f230a46f43',
        '92e072a2-3b10-44ad-b282-2a24a33bf7fc',
        'e61e9f66-74db-4fa8-bbb9-141a8a940d9b',
    ]:
        source = remove_uuid(source, uuid)
    source = insert_before_symbols(source, wire('68.58 97.79', '95.25 97.79', 'a6d5b788-b39e-4503-998b-202610080001'))
    notes = {
        '1cd1c65d-cf7e-4c3f-a901-9b829aa95378': 'ELECTRONIC SWITCH FOR THE DRIVE RELAY COIL\n\nDRIVE_ESTOP_OK_POS feeds Q2 gate through R5.\nWith the NC emergency loop closed and power inhibit\nLOW, Q2 completes the coil-current path:\n\nDRIVE_ESTOP_OK_POS -> L2 -> Q2 -> PACK_NEG\n\nThe energized coil closes K3. Q2 carries coil\ncurrent, not motor current. No holding contact.\n\nR5 limits feed current, including during inhibit.\nR6 pulls the gate low when the feed disappears.\nD5 clamps gate voltage. L2 represents the coil\ninside the selected relay, not a separate part.\nExact relay, MOSFET and ratings remain provisional.',
        '37047f3e-0592-4770-8101-ee4ef0322111': 'HARDWIRED DRIVE EMERGENCY STOP\n\nPCB-C mushroom NC: J9.3 feed -> contact -> J9.4.\nDRIVE_ESTOP_OK_POS is its returned control supply.\nPressing the mushroom or opening the loop removes\ncoil power independently of STM, Orin and UI.\n\nReleasing restores driver power if inhibit is LOW.\nNo physical Drive Enable or Disable switch remains.\nUI Disable stops motion in STM, keeping power ON.\nReturned voltage is not proof of contact integrity.',
        '536022fd-ab77-422b-870a-6e42f6d7ff58': 'DRIVE MOTOR POWER SWITCHING\n\nK3 connects DRIVE_FUSED_POS to DRIVE_SW_POS,\nsupplying the motor driver when L2 is energized.\nK3 and the represented coil L2 belong to the same\nselected relay/contactor. K4 self-hold is removed.\n\nOpening K3 interrupts the normal battery feed,\nwithout intentionally switching off logic or Orin.\nDriver power may return before UI motion Enable.\n\nRemoving power does not guarantee immediate stop.\nConsider coasting, regeneration and stored energy.\nRelay/contact ratings and release time need review.',
        'ba25d37b-849b-4468-aad5-865fb147e5ba': 'AUTOMATIC POWER / SEPARATE UI MOTION PERMISSION\n\nMain ON + mushroom released + inhibit LOW:\nK3 energizes without a start button or self-hold.\nEmergency release restores POWER, not motion.\n\nSTM must latch drive motion DISABLED after boot,\nreset, emergency or fault recovery. Fresh UI Enable\npermits only fresh commands after readiness checks.\nUI Disable stops and rejects motion, power stays ON.\n\nFirmware changes deferred until board design.\nPWM reset/boot conditioning belongs on PCB-B.\nDO NOT OPERATE WITH UNCHANGED FIRMWARE.\nController-loss response still needs qualification.',
        'db133eac-75de-446a-8d7d-f309085135d4': 'DRIVE POWER INHIBIT - NOT UI DISABLE\n\nDRIVE_INHIBIT_HI HIGH drives Q3 through R11.\nQ3 pulls Q2 gate LOW and releases the power relay.\nR7 pulls Q3 gate LOW when its input is undriven.\nWith inhibit LOW and emergency return present,\nthe drive relay energizes automatically.\n\nRetained for an explicit power-removal function.\nDo not use it for ordinary UI motion Disable.\nSTM owns motion permission and safe PWM outputs.\nReset/cable loss does not assert this inhibit.\nThis is not a completed controller-loss interlock.\nDrawn circuitry and parts are not safety-qualified.',
    }
    for uuid, message in notes.items():
        source = replace_note(source, uuid, message)
    return source

def arm(source):
    for uuid in [
        '263de110-60d7-4014-ad41-5ea758f8dfc2', # K6 auxiliary self-hold
        'b213f879-b325-4f3a-8d46-e825ce3cc670',
        '61f7d0a3-0c86-4810-b11a-17a533ce9aa3',
        '428f5a5f-a03f-407a-848d-ea211e6c2336',
        '5a43876d-7e33-4ab3-bee4-841913ded47c',
        '9aac206a-4ab6-44a6-8b72-277c75d1002e',
        '0fe0f47d-0cc1-4976-b821-95ae42695e36',
        'b35bb913-13e5-48e2-9474-9492cdf3af22',
    ]:
        source = remove_uuid(source, uuid)
    source = insert_before_symbols(source, wire('45.72 102.87', '92.71 102.87', 'a6d5b788-b39e-4503-998b-202610080002'))
    notes = {
        '32a0ca4a-25a7-4a14-8ee7-a397b57bf7a7': 'ELECTRONIC SWITCH FOR THE ARM RELAY COIL\n\nARM_ESTOP_OK_POS feeds Q4 gate through R12.\nWith emergency NC closed and power inhibit LOW,\nQ4 completes the relay-coil current path:\n\nARM_ESTOP_OK_POS -> L3 -> Q4 -> PACK_NEG\n\nThe energized coil closes K5. No holding contact.\nQ4 carries coil current, not servo load current.\nR12 limits feed current, including during inhibit.\nR13 pulls the gate low when the feed disappears.\nD8 clamps gate voltage. L3 represents the coil\ninside K5, not a separate purchased inductor.\nRelay/MOSFET selection and ratings remain TBD.',
        '93722a52-bcdc-4137-ad46-813f3b781567': 'ARM POWER SWITCHING\n\nK5 connects ARM_7V5_UNSW_POS to the arm shunt\nand output fuse when its represented coil L3\nis energized. K5 and L3 are one relay assembly.\nK6 auxiliary self-hold is removed.\n\nEmergency NC opening releases K5 independently\nof STM, Orin and UI; logic/compute stay powered.\nRelease restores power when inhibit is LOW.\n\nUI Disable is Orin stop/hold with torque retained.\nEmergency power removal can remove holding torque.\nThe arm or payload may fall under gravity.\nPower interruption is not a mechanical brake.',
        '9d5a202b-6fcd-4165-b167-5f5aba2b955f': 'ARM POWER INHIBIT - NOT UI DISABLE\n\nARM_INHIBIT_HI HIGH drives Q5 through R15.\nQ5 pulls Q4 gate LOW and releases K5.\nR14 pulls Q5 gate LOW when its input is undriven.\nInhibit LOW + emergency return present gives power.\nPower removal may remove holding torque.\n\nUI Disable is enforced by Orin: stop/cancel and\nreject trajectories while retaining holding torque.\nDo not map it to this power-inhibit input.\nSTM reset/cable loss does not assert this inhibit.\nController-loss/Orin timeout fallback remains TBD.\nNo qualified safety interlock is implied.',
        'b074ec5a-6b84-471b-a4c6-a287910eb748': 'AUTOMATIC ARM POWER / ORIN MOTION PERMISSION\n\nMain ON + emergency released + inhibit LOW:\nK5 energizes without a physical start or self-hold.\nUser confirms power-up alone does not move SO-101;\nretain a power-cycle check before commissioning.\n\nEmergency cancels trajectories and latches Orin\narm permission OFF. Release restores POWER only.\nFresh UI Enable via STM to Orin needs acknowledged\nreadiness; no replay of old commands/trajectories.\nUI Disable stops/holds with servo torque retained.\n\nFirmware/Orin implementation is deferred.\nDO NOT OPERATE UNTIL THESE CONTRACTS ARE TESTED.',
        'f2234ed1-9f9b-4acf-8317-59f7cde893a8': 'HARDWIRED ARM EMERGENCY STOP\n\nPCB-C mushroom NC: J9.6 feed -> contact -> J9.7.\nARM_ESTOP_OK_POS is returned coil/control voltage,\nnot the arm 7.5 V load supply or an STM GPIO.\nPressing or opening this loop removes coil power.\n\nNo physical Arm Enable or Disable switch remains.\nAutomatic power return does not restore permission.\nOrin owns arm execution; STM forwards UI/status.\nEmergency status conditioning is still pending.',
    }
    for uuid, message in notes.items():
        source = replace_note(source, uuid, message)
    return source

def connectors(source):
    for uuid in ['0e1e6df3-b856-4b24-8b9d-f7ce9ab34264', '9d3dd344-b560-4aa6-b5d4-ca1a5806f767',
                 '332f4b01-17f4-494e-a8ff-c1eea72beee7', 'aff245b9-00ca-46c7-ae0e-4b2a415859af']:
        source = remove_uuid(source, uuid)
    source = insert_before_symbols(source, no_connect('172.72 81.28', 'a6d5b788-b39e-4503-998b-202610080003') + no_connect('185.42 83.82', 'a6d5b788-b39e-4503-998b-202610080004'))
    source = replace_note(source, '952d946c-6e28-4b38-8975-ccf6221dc3fa', 'J9 - MAIN / HARDWIRED EMERGENCY ONLY\n\nPins 1/2: main feed and command return.\nPins 3/4: drive mushroom NC feed/return.\nPins 6/7: arm mushroom NC feed/return.\nPins 5/8: RESERVED / NO-CONNECT.\nNo physical Drive/Arm Enable/Disable contacts.\n\nReleased mushroom permits automatic actuator\npower, subject to supply and power inhibits.\nPressed mushroom cuts coil power independently\nof STM, Orin and UI. No start/self-hold path.\n\nUI motion permission is separate: STM drive,\nOrin arm. Fresh Enable required after recovery.\nBattery-level controls, NOT GPIO. Ratings TBD.\nMain feed may be live with main OFF.')
    source = replace_note(source, '6896a467-a65a-4f80-a29f-9c54c536ba57', 'ORIN AND UNFINISHED INTERFACES\n\nJ8.15/.16 reserve the Orin button contact pair.\nJ11 stays unwired/DNP until the actual carrier\nshutdown/wake interface is qualified.\nDo not assume contact pairs are GPIO or PACK_NEG.\nHeartbeat loss does not prove OS shutdown.\n\nReset pass-through is wired; PCB-B conditioning\nand emergency auxiliary sensing remain pending.\nDrive/arm relay migration is drawn, not qualified.\nFirmware/Orin permission handling is deferred.\nNOT FOR FABRICATION OR OPERATION.\nSee PCB_CONTROL_ARCHITECTURE.md and connector P3.')
    return source

def root(source):
    for uuid in [
        '00cc88f7-db37-436f-a1b8-9adec4791cc2', '03f3fbe3-de1b-4ae1-8439-c6b98c04739b',
        '372dadce-8826-47ef-a1f7-634e7e6df69d', '6fbfe7c9-5f63-4885-9283-cfeaf0ffceca',
        '886ea39a-eb0a-4905-919b-8668ecd82067', '8c65ca93-8054-4366-8004-5deb3f8f0619',
        '8ee7845c-9ca9-47ae-8749-7660b4339ea4', 'ce563142-db06-49db-992a-cb9a6278d879',
        'cf4f75fb-fe62-4aed-8c90-6af14935e116', 'eab355ad-ec2e-4f9c-bfab-b93d58c22e1b',
    ]:
        source = remove_uuid(source, uuid)
    count = 0
    for sheet in list(nodes(source)):
        if not sheet.startswith('(sheet\n'):
            continue
        new = sheet
        for child in nodes(sheet):
            match = re.match(r'\(pin "([^"]+)"', child)
            if match and match[1] in START_NAMES:
                new = new.replace('\t\t' + child + '\n', '', 1)
                count += 1
        source = source.replace(sheet, new, 1)
    assert count == 4, count
    return replace_note(source, '1e9fea8b-7b60-4ead-91b6-7162c10c2031', 'UI MOTION / AUTOMATIC ACTUATOR POWER\nDESIGN IN PROGRESS - NOT FOR FABRICATION\n\nPanel: Main, E-stop, STM Reset, Orin power request.\nUI Drive/Arm Enable/Disable controls MOTION only.\nSTM owns drive; Orin owns arm stop/hold/permission.\n\nMain ON + emergency released + inhibits LOW:\ndrive/arm power ON without physical start buttons.\nEmergency removes actuator power independently.\nRelease restores POWER, never motion permission.\nFresh acknowledged UI Enable; no stale replay.\n\nK4/K6 self-hold and start nets are removed.\nJ9.5/.8 reserved NC; reset pair J8 -> J10 retained.\nStatus/reset/Orin interfaces still need qualification.\nController-loss/PWM boot conditioning pending.\nFirmware changes DEFERRED; no hardware approval.')

if __name__ == '__main__':
    print('*** Begin Patch')
    patch_file('03_drive_safety.kicad_sch', drive)
    patch_file('04_arm_safety.kicad_sch', arm)
    patch_file('07_connectors.kicad_sch', connectors)
    patch_file('AMR_Power_Safety_A.kicad_sch', root)
    print('*** End Patch')
