"""Metadata-only cleanup: no wires, net labels, ports or component identities change."""
import re
import textwrap
from layout_tools import *

def reflow(content, width=78):
    lines=str(content).splitlines()
    heading=lines[0]
    paras=re.split(r'\n\s*\n','\n'.join(lines[1:]).strip())
    body='\n\n'.join('\n'.join(textwrap.wrap(' '.join(p.splitlines()),width,
        break_long_words=False,break_on_hyphens=False)) for p in paras)
    return heading+('\n\n'+body if body else '')

def notes(entries):
    y=20.32;bottom_x=25.4
    for _,a in entries:
        if a[0]!='text' or str(a[1]).startswith('PCB-A LOCAL '):continue
        content=reflow(a[1]);a[1]=Quoted(content)
        h=len(content.splitlines())*2.12+7.62
        if y+h<=247.65:
            set_at(a,300.99,y,0);y+=h
        else:
            set_at(a,bottom_x,213.36,0);bottom_x+=116.84
        font(a,1.27);justify(a,'left','top')

patches=[]
for f in ['01_pack_entry.kicad_sch','02_branch_fuses.kicad_sch','03_drive_safety.kicad_sch',
          '04_arm_safety.kicad_sch','05_current_monitoring.kicad_sch',
          '06_regulators_logic.kicad_sch','07_connectors.kicad_sch','AMR_Power_Safety_A.kicad_sch']:
    raw,e=load(f)
    additions=[]
    for _,a in e:
        if a[0]=='paper' and f!='02_branch_fuses.kicad_sch':
            a[1]=Quoted('A2' if f=='07_connectors.kicad_sch' else 'A3')
    normalize_labels(e)
    if f not in ['07_connectors.kicad_sch','02_branch_fuses.kicad_sch','AMR_Power_Safety_A.kicad_sch']:
        notes(e)
        for _,a in e:
            if a[0]=='text' and str(a[1]).startswith('PCB-A LOCAL '):
                font(a,1.0);set_at(a,205.74,101.6,0);justify(a,'left','top')
    if f=='05_current_monitoring.kicad_sch':
        for _,a in e:
            if a[0]!='symbol':continue
            ref=str(prop(a,'Reference')[2])
            if ref in ['C24','C25']:
                x,y=map(float,child(a,'at')[1:3])
                horizontal_field(a,'Reference',x+7.62,y-2.54,1.27)
                horizontal_field(a,'Value',x+7.62,y,1.0)
            elif ref=='U2':
                effects=child(prop(a,'Value'),'effects')
                if not child(effects,'hide'):effects.append(['hide','yes'])
                horizontal_field(a,'Reference',102.4733,133.35,1.27)
                additions.append(text('INA226 ARM 0x41 provisional',102.4733,135.89,1.0))
            elif ref=='TP2':
                # A test point has its sole electrical pin at its origin.
                # Rotating its graphic clears SCL without moving the pin/wire.
                at=child(a,'at');set_at(a,float(at[1]),float(at[2]),90)
                horizontal_field(a,'Reference',128.27,156.21,1.27)
                horizontal_field(a,'Value',128.27,158.75,1.0)
    if f=='06_regulators_logic.kicad_sch':
        for _,a in e:
            if a[0]=='symbol' and prop(a,'Reference')[2]=='D10':
                horizontal_field(a,'Reference',116.84,42.418,1.27,'right')
                horizontal_field(a,'Value',100.33,55.88,1.0)
    if f=='AMR_Power_Safety_A.kicad_sch':
        for _,a in e:
            if a[0]=='sheet' and prop(a,'Sheetname')[2]=='Connectors':
                set_at(prop(a,'Sheetname'),167.64,97.79,0)
            elif a[0]=='sheet' and prop(a,'Sheetname')[2]=='Pack Entry':
                set_at(prop(a,'Sheetfile'),45.72,91.44,0)
                justify(prop(a,'Sheetfile'),'right','top')
            elif a[0]=='text':
                a[1]=Quoted(reflow(a[1],88));set_at(a,25.4,230,0)
                font(a,1.27);justify(a,'left','top')
    if f=='07_connectors.kicad_sch':
        note_y=20.32
        for _,a in e:
            if a[0]=='symbol':
                ref=str(prop(a,'Reference')[2]);x,y=map(float,child(a,'at')[1:3])
                if ref.startswith(('Q','R','U','C')):
                    if ref.startswith('R') and float(child(a,'at')[3])%180==90:
                        horizontal_field(a,'Reference',x,y-7.62,1.27,'center')
                        horizontal_field(a,'Value',x,y-4.445,1.0,'center')
                    elif ref.startswith(('R','C')):
                        horizontal_field(a,'Reference',x+5.08,y-2.54,1.27)
                        horizontal_field(a,'Value',x+5.08,y+1.27,1.0)
                    elif ref.startswith('U'):
                        horizontal_field(a,'Reference',x+7.62,y-17.78,1.27)
                        horizontal_field(a,'Value',x+7.62,y-14.605,1.0)
                    else:
                        horizontal_field(a,'Reference',x+10.16,y-7.62,1.27)
                        horizontal_field(a,'Value',x+10.16,y-4.445,1.0)
            if a[0]!='text':continue
            head=str(a[1]).splitlines()[0]
            if head.startswith('LED COMMON ANODE'):
                set_at(a,139.7,64.77,0);font(a,1.0);justify(a,'left','top')
            elif head.startswith('P17 AUX_SENSE') or head.startswith('PROVISIONAL LOW-CURRENT'):
                set_at(a,139.7,57.15 if head.startswith('P17') else 60.96,0)
                font(a,1.0);justify(a,'left','top')
            elif head in ['RESERVED','STM_ALIVE','ORIN_POWER_REQ','ORIN_SHUTDOWN_COMPLETE','USB_HUB_PGOOD - OPTIONAL / DEFERRED']:
                font(a,0.9)
            else:
                content=reflow(a[1],75);a[1]=Quoted(content)
                set_at(a,449.58,note_y,0);font(a,1.27);justify(a,'left','top')
                note_y+=len(content.splitlines())*2.12+10.16
    # Guard this phase: not one wire/junction/hierarchical port changes.
    for original,a in e:
        old=parse(original)
        if old[0] in ['wire','junction','hierarchical_label','no_connect']:
            assert a==old,(f,old[0])
        if old[0]=='symbol':
            for name in ['Reference','Value','Footprint','Datasheet']:
                assert prop(a,name)[2]==prop(old,name)[2],(f,name)
            assert child(a,'at')[1:3]==child(old,'at')[1:3],f
        if old[0]=='label':
            assert a[1]==old[1] and child(a,'at')==child(old,'at'),f
    patches.append(emit(f,raw,e,additions))
print('*** Begin Patch\n'+''.join(patches)+'*** End Patch')
