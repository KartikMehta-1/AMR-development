"""Emit reviewed native-source patches; never write KiCad files directly."""
from pathlib import Path
import copy, difflib, runpy, sys

REPO = Path(__file__).resolve().parents[2]
T = runpy.run_path(str(REPO/'PCB/_readability_cleanup_20261008/layout_tools.py'))
globals().update({k:T[k] for k in ('parse','dump','load','child','children','prop','Quoted','wire','label','text','uid','emit','libraries','move','set_at')})
PROJECT = T['PROJECT']

def hidden(s, key, value):
    p=next((p for p in children(s,'property') if p[1]==key),None)
    if p is None:
        p=copy.deepcopy(prop(s,'Footprint'));p[1]=Quoted(key);s.append(p)
    p[2]=Quoted(value)

def setpart(s, mpn, fp=None, url=None, value=None, maker=None):
    hidden(s,'Manufacturer Part Number',mpn)
    hidden(s,'Selection Status','DESIGN SELECTED; physical/thermal qualification before release')
    if maker:hidden(s,'Manufacturer',maker)
    if fp is not None:prop(s,'Footprint')[2]=Quoted(fp)
    if url:prop(s,'Datasheet')[2]=Quoted(url)
    if value:prop(s,'Value')[2]=Quoted(value)

def patch_file(path, old, new):
    if old==new:return ''
    lines=list(difflib.unified_diff(old.splitlines(),new.splitlines(),n=2,lineterm=''))[2:]
    return '*** Update File: '+path.as_posix()+'\n'+'\n'.join('@@' if x.startswith('@@') else x for x in lines)+'\n'

U13=parse('''(symbol "SN74LVC1G17DBVR" (pin_names (offset 0.762)) (exclude_from_sim no) (in_bom yes) (on_board yes)
 (property "Reference" "U" (at 0 10.16 0) (effects (font (size 1 1))))
 (property "Value" "SN74LVC1G17DBVR" (at 0 -10.16 0) (effects (font (size 1 1))))
 (property "Footprint" "Package_TO_SOT_SMD:SOT-23-5" (at 0 0 0) (effects (font (size 1 1)) (hide yes)))
 (property "Datasheet" "https://www.ti.com/lit/ds/symlink/sn74lvc1g17.pdf" (at 0 0 0) (effects (font (size 1 1)) (hide yes)))
 (property "Description" "Noninverting Schmitt buffer; DBV pin1NC2A3GND4Y5VCC; health-node load isolation" (at 0 0 0) (effects (font (size 1 1)) (hide yes)))
 (symbol "SN74LVC1G17DBVR_0_1" (rectangle (start -5.08 5.08) (end 5.08 -5.08) (stroke (width 0.254) (type default)) (fill (type background))))
 (symbol "SN74LVC1G17DBVR_1_1"
  (pin no_connect line (at -10.16 5.08 0) (length 5.08) (name "NC" (effects (font (size 0.762 0.762)))) (number "1" (effects (font (size 0.762 0.762)))))
  (pin input line (at -10.16 0 0) (length 5.08) (name "A" (effects (font (size 0.762 0.762)))) (number "2" (effects (font (size 0.762 0.762)))))
  (pin power_in line (at 0 -7.62 90) (length 2.54) (name "GND" (effects (font (size 0.762 0.762)))) (number "3" (effects (font (size 0.762 0.762)))))
  (pin output line (at 10.16 0 180) (length 5.08) (name "Y" (effects (font (size 0.762 0.762)))) (number "4" (effects (font (size 0.762 0.762)))))
  (pin power_in line (at 0 7.62 270) (length 2.54) (name "VCC" (effects (font (size 0.762 0.762)))) (number "5" (effects (font (size 0.762 0.762)))))))''')

def rename_supervisor(lib, cached=False):
    old='TLV803EA29DBZR';new='TLV803EA30DBZR'
    lib[1]=Quoted(('AMR_Power:' if cached else '')+new)
    for unit in children(lib,'symbol'):unit[1]=Quoted(str(unit[1]).replace(old,new))
    prop(lib,'Value')[2]=Quoted(new)
    prop(lib,'Footprint')[2]=Quoted('Package_TO_SOT_SMD:SOT-23')
    prop(lib,'Description')[2]=Quoted('3.08V active-low open-drain reset,200ms; GND1 RESET2 VDD3; health buffer input only; brownout qualification required')

patches=[]
libpath=PROJECT/'AMR_Power.kicad_sym';oldlib=libpath.read_text(encoding='utf-8');lib=parse(oldlib)
rename_supervisor(next(x for x in children(lib,'symbol') if x[1]=='TLV803EA29DBZR'))
lib.insert(-1,copy.deepcopy(U13))
newlibraw=oldlib.replace('TLV803EA29DBZR','TLV803EA30DBZR').replace('2.93V active-low open-drain reset','3.08V active-low open-drain reset')
newlibraw=newlibraw[:newlibraw.rfind(')')]+'\n'+dump(U13)+'\n'+newlibraw[newlibraw.rfind(')'):]
patches.append(patch_file(libpath,oldlib,newlibraw))

for filename in ['01_pack_entry','02_branch_fuses','03_drive_safety','04_arm_safety','05_current_monitoring','06_regulators_logic','07_connectors','AMR_Power_Safety_A']:
    raw,entries=load(filename+'.kicad_sch');add=[];byref={str(prop(a,'Reference')[2]):a for _,a in entries if a[0]=='symbol'}
    for ref,s in byref.items():
        if ref.startswith('R') and not ref.startswith(('RSH','RPRE')):
            fp='Resistor_SMD:R_2512_6332Metric' if ref in ['R22','R23','R40','R41'] else 'Resistor_SMD:R_0805_2012Metric'
            prop(s,'Footprint')[2]=Quoted(fp)
            hidden(s,'Procurement Specification','Value as shown; 1% thick-film; >=0.125W; 0805; voltage rating >=50V' if '0805' in fp else 'Value as shown; 1%; >=1W 2512; >=100V voltage rating; >=0.5W hot-board derated capacity')
        elif ref.startswith('TP'):
            prop(s,'Footprint')[2]=Quoted('TestPoint:TestPoint_Pad_D2.0mm');hidden(s,'Procurement Specification','PCB copper test pad; no fitted component')
        elif ref.startswith('C'):
            if ref in ['C3','C12','C14']:continue
            value=str(prop(s,'Value')[2]);fp='Capacitor_SMD:C_0805_2012Metric'
            if ref in ['C11','C16','C17','C21','C23','C30','C31']:fp='Capacitor_SMD:C_1206_3216Metric'
            prop(s,'Footprint')[2]=Quoted(fp)
            hidden(s,'Procurement Specification','Capacitance as shown; X7R; +/-10%; >=50V for battery/bus inputs, >=16V for logic; verify effective capacitance at operating bias, not nominal size alone')
        elif ref.startswith('Q'):
            prop(s,'Footprint')[2]=Quoted('Package_TO_SOT_SMD:SOT-23')
    for ref in ['R43','R44','R45','R46']:
        if ref in byref:hidden(byref[ref],'Procurement Specification','Value as shown; 0.1%; >=0.125W; 0805; matched divider tolerance')
    for ref in ['R1','R5','R12']:
        if ref in byref:
            setpart(byref[ref],'CRCW12064K70FKEAHP','Resistor_SMD:R_1206_3216Metric','https://www.vishay.com/docs/20043/crcwhpe3.pdf',maker='Vishay')
            hidden(byref[ref],'Procurement Specification','4.7k 1% 1206 high power 0.75W P70; assembled Rth<=110K/W; negative coil suppression reference 0.325W; pulse/endurance qualification required')
    selections={
      'Q1':('NVRGS055N06CLT1G','Package_TO_SOT_SMD:SOT-23','https://www.onsemi.com/pdf/datasheet/nvrgs055n06cl-d.pdf','NVRGS055N06CLT1G','onsemi'),
      'Q2':('PMV280ENEA,115','Package_TO_SOT_SMD:SOT-23','https://assets.nexperia.com/documents/data-sheet/PMV280ENEA.pdf','PMV280ENEA 100V','Nexperia'),
      'Q4':('PMV280ENEA,115','Package_TO_SOT_SMD:SOT-23','https://assets.nexperia.com/documents/data-sheet/PMV280ENEA.pdf','PMV280ENEA 100V','Nexperia'),
      'Q3':('2N7002P,215','Package_TO_SOT_SMD:SOT-23','https://assets.nexperia.com/documents/data-sheet/2N7002P.pdf',None,'Nexperia'),
      'Q5':('2N7002P,215','Package_TO_SOT_SMD:SOT-23','https://assets.nexperia.com/documents/data-sheet/2N7002P.pdf',None,'Nexperia'),
      'D1':('SS16-E3/61T','Diode_SMD:D_SMA','https://www.vishay.com/docs/88746/ss12.pdf','SS16 1A 60V','Vishay'),
      'D4':('SMAJ24CA','Diode_SMD:D_SMA','https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d','SMAJ24CA','Littelfuse'),
      'D7':('SMAJ24CA','Diode_SMD:D_SMA','https://www.littelfuse.com/assetdocs/tvs-diodes-smaj-datasheet?assetguid=13c2a823-03b8-4d1f-9ddc-9b44670aed9d','SMAJ24CA','Littelfuse'),
      'D3':('BZT52H-C12,115','Diode_SMD:D_SOD-123F','https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf',None,'Nexperia'),
      'D5':('BZT52H-C12,115','Diode_SMD:D_SOD-123F','https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf',None,'Nexperia'),
      'D8':('BZT52H-C12,115','Diode_SMD:D_SOD-123F','https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf',None,'Nexperia'),
      'U10':('TLV1702AIDGKR','Package_SO:VSSOP-8_3x3mm_P0.65mm','https://www.ti.com/lit/ds/symlink/tlv1702.pdf',None,'Texas Instruments'),
      'U11':('TLV803EA30DBZR','Package_TO_SOT_SMD:SOT-23','https://www.ti.com/lit/ds/symlink/tlv803e.pdf','TLV803EA30DBZR','Texas Instruments'),
      'U12':('VOS617A-4T','Package_SO:SSOP-4_4.4x2.6mm_P1.27mm','https://www.vishay.com/docs/83497/vos617a.pdf',None,'Vishay'),
      'U9':('TPS259480LYWPR','AMR_Power:TI_YWP0012A','https://www.ti.com/lit/ds/symlink/tps25948.pdf',None,'Texas Instruments'),
      'RSH3':('WSK2512R0100FEA','Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm','https://www.vishay.com/docs/30108/wsk2512.pdf','10m 1% 1W KELVIN','Vishay'),
      'RSH4':('WSK25125L000FEA','Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm','https://www.vishay.com/docs/30108/wsk2512.pdf','5m 1% 1W KELVIN','Vishay'),
      'J3':('43650-0215','Connector_Molex:Molex_Micro-Fit_3.0_43650-0215_1x02_P3.00mm_Vertical',None,None,'Molex'),
      'J6':('39-28-1023','Connector_Molex:Molex_Mini-Fit_Jr_5566-02A_2x01_P4.20mm_Vertical',None,None,'Molex'),
      'J9':('39-30-1080','Connector_Molex:Molex_Mini-Fit_Jr_5569-08A2_2x04_P4.20mm_Horizontal',None,None,'Molex'),
    }
    for ref,args in selections.items():
        if ref in byref:setpart(byref[ref],*args)
    for ref in ['D6','D9']:
        if ref in byref:prop(byref[ref],'Footprint')[2]=Quoted('LED_SMD:LED_0805_2012Metric');hidden(byref[ref],'Procurement Specification','Green 0805 LED; footprint cathode pad1; suitable visibility at 2-5mA')
    if 'R45' in byref:prop(byref['R45'],'Value')[2]=Quoted('33.2k 0.1% OVLO')
    if 'C12' in byref:
        setpart(byref['C12'],'UPW1V681MHD','Capacitor_THT:CP_Radial_D12.5mm_P5.00mm','https://www.nichicon.co.jp/english/series_items/catalog_pdf/e-upw.pdf','680uF 35V LOW-ESR','Nichicon')
    if 'C3' in byref:
        prop(byref['C3'],'Footprint')[2]=Quoted('Capacitor_THT:CP_Radial_D5.0mm_P2.00mm');hidden(byref['C3'],'Procurement Specification','10uF >=35V radial; diameter5mm pitch2mm; exact purchase selection pending')
    if 'C14' in byref:
        prop(byref['C14'],'Footprint')[2]=Quoted('Capacitor_THT:CP_Radial_D6.3mm_P2.50mm');hidden(byref['C14'],'Procurement Specification','220uF16V LOW-ESR; diameter6.3mm pitch2.5mm; LM2596 stable ESR/ripple envelope needs exact part verification')
    if 'D10' in byref:prop(byref['D10'],'Footprint')[2]=Quoted('Diode_THT:D_DO-201AD_P15.24mm_Horizontal')
    if 'MOD2' in byref:setpart(byref['MOD2'],'I1C2W010A120V-001-R',value='i1C ORIN ADAPTER - 12/19V TBD',maker='TDK-Lambda');hidden(byref['MOD2'],'Integration Status','Supported daughtercard interface; NOT the six-pin module symbol; manufacturer trim/caps/fuse/landing still required')
    if 'MOD3' in byref:setpart(byref['MOD3'],'I6A24014A033V-001-R',value='i6A USB 5V ADAPTER',maker='TDK-Lambda');hidden(byref['MOD3'],'Integration Status','Supported daughtercard interface; NOT the seven-pin module symbol; manufacturer trim/caps/fuse/landing still required')
    if filename=='07_connectors':
        prop(byref['R63'],'Value')[2]=Quoted('470 1% AUX FEED')
        prop(byref['R68'],'Value')[2]=Quoted('100k 1% HEALTH PULLUP')
        child(byref['U11'],'lib_id')[1]=Quoted('AMR_Power:TLV803EA30DBZR')
        cached=next(a for _,a in entries if a[0]=='lib_symbols')
        rename_supervisor(next(s for s in children(cached,'symbol') if s[1]=='AMR_Power:TLV803EA29DBZR'),True)
        newlib=copy.deepcopy(U13);newlib[1]=Quoted('AMR_Power:SN74LVC1G17DBVR');cached.append(newlib)
        for i,(original,a) in enumerate(entries):
            if a[0]=='wire' and child(a,'pts')[1:]==[['xy','248.92','248.92'],['xy','265.43','248.92']]:entries[i]=(original,None)
            if a[0]=='label' and a[1]=='AUX_HEALTHY_NODE' and child(a,'at')[1]=='336.55':a[1]=Quoted('AUX_HEALTHY_DRIVE')
        add += [wire((260.35,248.92),(265.43,248.92)),label('AUX_HEALTHY_DRIVE',(260.35,248.92),180,1)]
        s=copy.deepcopy(byref['U11']);child(s,'lib_id')[1]=Quoted('AMR_Power:SN74LVC1G17DBVR');child(s,'uuid')[1]=Quoted(uid());set_at(s,248.92,302.26,0)
        prop(s,'Reference')[2]=Quoted('U13');set_at(prop(s,'Reference'),261.62,307.34,0)
        prop(s,'Value')[2]=Quoted('SN74LVC1G17DBVR');set_at(prop(s,'Value'),261.62,310.515,0)
        s[:]=[x for x in s if not(isinstance(x,list) and x[0]=='pin')]
        for n in range(1,6):s.append(['pin',Quoted(str(n)),['uuid',Quoted(uid())]])
        inst=child(child(child(s,'instances'),'project'),'path');child(inst,'reference')[1]=Quoted('U13')
        setpart(s,'SN74LVC1G17DBVR','Package_TO_SOT_SMD:SOT-23-5','https://www.ti.com/lit/ds/symlink/sn74lvc1g17.pdf',maker='Texas Instruments')
        hidden(s,'Description','Noninverting Schmitt buffer; DBV pin1NC2A3GND4Y5VCC; health-node load isolation')
        add.append(s)
        add += [['no_connect',['at','238.76','297.18'],['uuid',Quoted(uid())]],
                wire((233.68,302.26),(238.76,302.26)),label('AUX_HEALTHY_NODE',(233.68,302.26),180,1),
                wire((259.08,302.26),(266.7,302.26)),label('AUX_HEALTHY_DRIVE',(266.7,302.26),0,1),
                wire((248.92,294.64),(248.92,289.56)),label('LOGIC_3V3',(248.92,289.56),0,1),
                wire((248.92,309.88),(248.92,316.23)),label('PACK_NEG',(248.92,316.23),0,1)]
        c=copy.deepcopy(byref['C35']);move(c,0,35.56);child(c,'uuid')[1]=Quoted(uid());prop(c,'Reference')[2]=Quoted('C36')
        for p in children(c,'pin'):child(p,'uuid')[1]=Quoted(uid())
        inst=child(child(child(c,'instances'),'project'),'path');child(inst,'reference')[1]=Quoted('C36')
        add.append(c);add += [wire((207.01,298.45),(207.01,293.37)),label('LOGIC_3V3',(207.01,293.37),180,1),wire((207.01,306.07),(207.01,311.15)),label('PACK_NEG',(207.01,311.15),180,1)]
        add.append(text('HEALTH OUTPUT BUFFER\nU13 separates the comparator/reset pull-up from Q12 gate and Q13 base.\nAUX_HEALTHY_NODE is input only; AUX_HEALTHY_DRIVE drives both loads.\nFail-low qualification below 1.65V remains a commissioning gate.',139.7,330.2,1.27))
    # Bring current notes together without disturbing their positions/size.
    for _,a in entries:
        if a is None or a[0]!='text':continue
        v=str(a[1]);v=v.replace('REMOTE 10k EOL','REMOTE 470-OHM EOL').replace('10k EOL','470-ohm EOL').replace('10 k EOL','470-ohm EOL')
        v=v.replace('ABB MCB-10 NO CANDIDATE: 3.3 V / 0.33 mA CONTACT COMPATIBILITY HOLD','IDEC GOLD NO: 3.3 V / 7 mA CLOSED; FLOATING REMOTE 470-OHM EOL')
        v=v.replace('ABB CANDIDATE','IDEC CANDIDATE').replace('ABB MPET4-10R','IDEC XW1E-BV412MR').replace('MCBH-00','integral holder').replace('MCB-01','independent NC').replace('MCB-10','floating NO')
        a[1]=Quoted(v)
    patches.append(emit(filename+'.kicad_sch',raw,entries,add))
selected=patches
if len(sys.argv)>1:
    selected=[p for p in patches if p.startswith('*** Update File: ') and '/'+sys.argv[1]+'\n' in p.split('@@',1)[0]]
    assert len(selected)==1,sys.argv[1]
print('*** Begin Patch\n'+''.join(selected)+'*** End Patch')
