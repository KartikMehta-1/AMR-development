"""Emit adapter metadata and USB-fuse population patches; no native writes."""
from pathlib import Path
import copy, runpy
H=Path(__file__).resolve().parent
L=runpy.run_path(str(H.parents[1]/'PCB/_readability_cleanup_20261008/layout_tools.py'))
name='Converter_Adapter_2xPhoenix1720796_4Node_DRAFT'
dest=L['PROJECT']/'AMR_Power.pretty'/f'{name}.kicad_mod'
assert not dest.exists()
patch='*** Add File: '+dest.as_posix()+'\n'+'\n'.join('+'+x for x in (H/'Converter_Candidates.pretty'/dest.name).read_text(encoding='utf-8').splitlines())+'\n'
for filename in ['06_regulators_logic.kicad_sch','02_branch_fuses.kicad_sch']:
    raw,entries=L['load'](filename)
    for _,a in entries:
        if a[0]=='symbol':
            ref=str(L['prop'](a,'Reference')[2])
            if ref in ['MOD1','MOD2','MOD3']:
                L['prop'](a,'Footprint')[2]=L['Quoted']('AMR_Power:'+name)
                def h(k,v):
                    p=next((p for p in L['children'](a,'property') if p[1]==k),None)
                    if p:p[2]=L['Quoted'](v)
                    else:
                        p=copy.deepcopy(L['prop'](a,'Footprint'));p[1:3]=[L['Quoted'](k),L['Quoted'](v)];a.append(p)
                h('Interface Header Manufacturer Part Number','1720796')
                h('Interface Header Quantity','2 per PCB-A adapter boundary')
                h('Interface Cable Mate Manufacturer Part Number','1777833')
                h('Interface Cable Mate Quantity','2 per PCB-A adapter boundary; external assembly separately counted')
                h('Assembly Note','Footprint represents two PCB-A power headers, NOT raw module or installed assembly geometry. Supported separate converter assembly and short coded input/output harnesses required; identical uncoded plugs must not interchange battery/output. Internal trim/enable/local caps remain daughtercard work.')
                h('Selection Status','DRAFT supported external-assembly boundary; raw converter daughtercard layout, coding, thermal and fit HOLD')
            elif ref=='F8':
                assert L['child'](a,'dnp')[1]=='yes'
                L['child'](a,'dnp')[1]='no'
                L['prop'](a,'Value')[2]=L['Quoted']('5 A USB CONVERTER INPUT - PROVISIONAL')
        elif a[0]=='text':
            txt=str(a[1])
            if txt.startswith('ARM 7.5 V CONVERTER INTERFACE'):
                a[1]=L['Quoted']('ARM 7.5 V CONVERTER INTERFACE\n\nMOD1 retains the REES52 XL4016E1 supported converter assembly. Its assigned\nfootprint is TWO PCB-A power headers, not the raw module or mounting holes.\nA supported assembly and short coded IN/OUT power harnesses are required.\n\nInput ARM_CONV_FUSED_POS; output ARM_7V5_UNSW_POS feeds K5 on Arm Safety.\nThe converter can stay energized when emergency contacts remove arm power.\nTP7 measures voltage before K5.\n\nVerify output setting, support geometry, cooling, polarity and load before use.')
            elif txt.startswith('PROVISIONAL USB CONVERTER INTERFACE'):
                a[1]=L['Quoted']('SUPPORTED USB CONVERTER INTERFACE\n\nTDK i6A external assembly; PCB-A footprint is two power headers.\n5 V setting, 8 A capacity reserve; U9 limit remains 6 A. Thermal/tolerance HOLD.')
            elif txt.startswith('PROVISIONAL DAUGHTERCARD INTERFACE'):
                a[1]=L['Quoted']('SUPPORTED ORIN CONVERTER INTERFACE\n\nTDK i1C external assembly; PCB-A footprint is two power headers.\n12 V default / 19 V DNP trim only after carrier verification; pins5/6 remain NC.')
            elif txt.startswith('SEPARATE ORIN AND USB POWER SUPPLIES'):
                a[1]=L['Quoted']('SEPARATE ORIN AND USB POWER SUPPLIES\n\nMOD2 is a supported TDK i1C interface, NOT its raw six pins. 12 V default;\n19 V is only a planning option until carrier input/polarity are established.\nRSH3 = 10mohm four-terminal WSK2512; U7 monitors Orin voltage/current.\nPins5/6 are NC placeholders, not raw module enable/power-good.\n\nMOD3 uses supported TDK i6A, 4.47k local trim for 5 V; F8 must be populated.\nMaker overall tolerance is +/-4%, NOT +/-1%: USB tolerance remains HOLD.\n8 A reserve does not raise U9 nominal 6 A limit. RSH4 = 5mohm; U8 monitors.\nUSB_5V is separate from logic and upstream USB VBUS; no backfeed permitted.\nU9 OV nominal5.184 V, extreme5.087-5.325 V: possible high-output nuisance OFF.\nDo not widen OVLO blindly; qualify output/hub, ripple, inrush and cooling.')
            elif 'F8 is currently DNP pending branch qualification.' in txt:
                a[1]=L['Quoted'](txt.replace('downstream. F8 is currently DNP pending branch qualification.','downstream. Populate F8 for the intended USB supply path;\nits nominal5 A rating still needs hot/inrush qualification.'))
    patch+=L['emit'](filename,raw,entries)
print('*** Begin Patch\n'+patch+'*** End Patch')
