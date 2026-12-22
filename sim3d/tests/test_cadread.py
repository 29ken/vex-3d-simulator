#!/usr/bin/env python3
"""Names and materials from a STEP file's text, written the way SolidWorks writes them: each placed part is called
"NAUO12", and its real name and density are records elsewhere in the file. Instant.

  sim3d/.deps/venv/bin/python -I sim3d/tests/test_cadread.py"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools'))
import cadread

STEP = r"""ISO-10303-21;
DATA;
#1=PRODUCT('Robot','Robot','',(#90));
#2=PRODUCT_DEFINITION_FORMATION('','',#1);
#3=PRODUCT_DEFINITION('design','',#2,#91);
#10=PRODUCT('36T High Strength Gear','36T High Strength Gear','it''s; a gear',(#90));
#11=PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#10,.NOT_KNOWN.);
#12=PRODUCT_DEFINITION('design','',#11,#91);
#20=PRODUCT('Bras \X2\00E9\X0\l\X\E9ment','','',(#90));
#21=PRODUCT_DEFINITION_FORMATION('','',#20);
#22=PRODUCT_DEFINITION('design','',#21,#91);
#30=NEXT_ASSEMBLY_USAGE_OCCURRENCE('NAUO1','36T; gear','36T',#3,#12,$);
#31 = NEXT_ASSEMBLY_USAGE_OCCURRENCE ( 'NAUO2', ' ', ' ', #3,
  #12, $ ) ;
#32=NEXT_ASSEMBLY_USAGE_OCCURRENCE('NAUO3','','',#3,#22,$);
#40=PROPERTY_DEFINITION('material property','density',#12);
#41=REPRESENTATION('density',(#42),#92);
#42=MEASURE_REPRESENTATION_ITEM('density',POSITIVE_RATIO_MEASURE(1420.),#93);
#43=PROPERTY_DEFINITION_REPRESENTATION(#40,#41);
ENDSEC;
END-ISO-10303-21;
"""
with tempfile.TemporaryDirectory() as tmp:
    path = os.path.join(tmp, 'a.step')
    open(path, 'w').write(STEP)
    names, density = cadread.step_info(path)
bad = 0
for what, got, want in (
        ('each numbered part gets its real name', names, {'NAUO1': '36T High Strength Gear', 'NAUO2': '36T High Strength Gear', 'NAUO3': 'Bras \u00e9l\u00e9ment'}),
        ('and its material\'s density', density, {'36T High Strength Gear': 1420.0})):
    good = got == want
    bad += not good
    print('%s  %s%s' % ('ok  ' if good else 'FAIL', what, '' if good else '   (got: %s)' % got))
print('\n%s' % ('all passed' if not bad else '%d FAILED' % bad))
sys.exit(bool(bad))
