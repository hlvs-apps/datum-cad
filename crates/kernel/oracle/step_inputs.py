#!/usr/bin/env python3
"""step_inputs.py FOLDER SEED ROUNDS DAMAGED [FILE ...]: STEP files for step_rewrite.

A short file, one with a record of every class of entities.tbl, ROUNDS times files with a dozen records of each class that
have odd and wrong parameters, then DAMAGED of all these (and of the FILEs) with random damage in the text. Prints
the names of the files.

The goldens are made with 1 0 55 (step_rewrite) and 2 4 2500 (step_rewrite_all)."""
import os, pathlib, random, re, sys

table = pathlib.Path(__file__).resolve().parent.parent / "occt-step/src/entities/entities.tbl"
T = table.read_text().split('\n')
cls={};enums={};sels={};cur=None
for l in T:
    if not l or l[0]=='#': continue
    w=l.split()
    if l[0]!=' ':
        cur=w[1]; kind=w[0]
        if kind=='class': cls[cur]=dict(base=w[3] if len(w)>3 else None,fields=[],step=None,short=None,cx=[],lines=[])
        elif kind=='enum': enums[cur]=[]
        elif kind=='select': sels[cur]=[]
        continue
    if kind=='enum': enums[cur].append(w[1])
    elif kind=='select':
        if w[0]!='member': sels[cur].append(w[0].split('=')[0])
        else: sels[cur].append('member:'+w[1])
    else:
        c=cls[cur]
        if w[0].endswith(':'): c['fields'].append((w[0][:-1],w[1],' '.join(w[2:])))
        elif w[0]=='step': c['step']=w[1]; c['short']=w[2] if len(w)>2 else None
        elif w[0]=='complex': c['cx'].append(w[1:])
        c['lines'].append(l.strip())
def chain(c):
    r=[]
    while c: r.append(c); c=cls[c]['base']
    return r
def fields(c): return [f for k in reversed(chain(c)) for f in cls[k]['fields']]
folder, seed, rounds, damaged = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
rnd=random.Random(seed)
def derived(t): return [c for c in cls if t in chain(c) and (cls[c]['step'] or cls[c]['cx'])]
D={}
strs=["''","'a'","'a''b'","'\\X2\\00E4\\X0\\x'","'\\X\\E4'","'\\S\\d'","'\\PB\\\\S\\1'","'back\\\\slash'","'line\nbreak'","'  ,  '","'x\\N\\y\\T\\z'","'\\X4\\0001F600\\X0\\'","'\xe4\xf6'","'"+"long text with blanks "*6+"'","'"+"x"*90+"'","'"+"ab_"*40+"'","'\\X2\\123\\X0\\'","'\\X2\\12345\\X0\\'","'\\'","'\\\\'","'\\X0\\'","'\\Xzz\\'","'''','''","'a'  '"]
def real():
    if CLEAN: return '1.5'
    return rnd.choice(["0.","1.","-1.5","1.E-07","123.456789012345","-123.456789012345","999.99999999999999","1000.","0.1","-0.1","0.09999999","3.14159265358979","1.5E+100","-2.5E-300","1e3","5","+4.","1.2.3",".5","-.5E1"])
CLEAN=False;SQ=False
def val(t,bad=0.02):
    if CLEAN: bad=0
    if rnd.random()<bad: return rnd.choice(["$","*","1","1.5",".T.","'s'","(1,2)","()","#1","#999999","FOO(1.)","\"A0\"",".NOPE.","X","&","?","LENGTH_MEASURE(1.)","((1.,2.))"])
    if t.startswith('[['):
        ragged=t.endswith('..]'); i=t[2:].split(']')[0]; r=rnd.randint(1,4); c=rnd.randint(1,7)
        if CLEAN or SQ: r=c=3
        return '('+','.join('('+','.join(val(i,bad/4) for _ in range(c if not ragged else rnd.randint(1,6)))+')' for _ in range(r))+')'
    if t[0]=='[':
        return '('+','.join(val(t[1:-1],bad/4) for _ in range(2 if CLEAN else rnd.choice([0,1,2,3,3,9])))+')'
    if t=='str': return rnd.choice(strs) if not CLEAN and rnd.random()<.5 else "'n'"
    if t=='int': return str(rnd.choice([0,1,-5,2147483647,99999999999,7]))
    if t=='real': return real()
    if t=='bool': return rnd.choice(['.T.','.F.'])
    if t=='logical': return rnd.choice(['.T.','.F.','.U.'])
    if t=='any': return ref(None)
    if t=='member': return rnd.choice(['LENGTH_MEASURE','PLANE_ANGLE_MEASURE','POSITIVE_RATIO_MEASURE','COUNT_MEASURE','WRONG'])+'(%s)'%real() if rnd.random()<.9 else real()
    if t in('coords','xyz'): return '('+','.join(real() for _ in range(rnd.choice([2,3,3,3,1,4])))+')'
    if t=='direction_count': return rnd.choice(['U_DIRECTION_COUNT(3)','V_DIRECTION_COUNT(4)','W(3)','5'])
    if t=='box_characteristic': return rnd.choice(['BOX_HEIGHT(1.)','BOX_WIDTH(2.)','BOX_SLANT_ANGLE(3.)','BOX_ROTATE_ANGLE(4.)','B(1.)'])
    if t in enums: return rnd.choice([x for x in enums[t] if x!='-'])
    if t in sels:
        o=rnd.choice(sels[t]) if sels[t] else None
        if o is None: return '#1'
        if o=='member:trimming': return rnd.choice(['PARAMETER_VALUE(%s)'%real(),real()])
        if o=='member:marker': return rnd.choice(['MARKER_TYPE(.DOT.)','MARKER_TYPE(.X.)','.DOT.','MARKER_TYPE(.NIX.)'])
        if o in('member:size','StepBasic_SizeMember'): return rnd.choice(['POSITIVE_LENGTH_MEASURE(2.)','3.'])
        if o in('member:named','StepData_SelectNamed'): return rnd.choice(["IDENTIFIER('abc')","MESSAGE('x')","'plain'"])
        if o=='StepVisual_NullStyleMember': return 'NULL_STYLE(.NULL.)'
        return ref(o)
    return ref(t)
def ref(t):
    if t is None: return '#%d'%rnd.randint(1,NB)
    d=D.get(t)
    if d is None: d=D[t]=derived(t)
    l=[i for c in d for i in PLACE.get(c,[])]
    return '#%d'%rnd.choice(l) if l and (CLEAN or rnd.random()<.98) else '#%d'%rnd.randint(1,NB)
def tyof(c,n):
    for k in chain(c):
        for f in cls[k]['fields']:
            if f[0]==n: return f[1],f[2]
    return 'str',''
def psplit(x):
    r=[];cur='';q=False
    for ch in x:
        if ch=='"': q=not q
        if ch==',' and not q: r.append(cur.strip());cur=''
        else: cur+=ch
    if cur.strip(): r.append(cur.strip())
    return r
def params(c,spec):
    out=[]
    for p in spec:
        if p[0]=='*': out.append('*' if CLEAN or rnd.random()<.97 else val('int')); continue
        if p[0]=='-': out.append("'dup'"); continue
        n=re.match(r'\w+',p).group(0); t,a=tyof(c,n)
        if ('?' in p or a.startswith('?')) and not CLEAN and rnd.random()<.4: out.append('$')
        else: out.append(val(t))
    if not CLEAN and rnd.random()<.01: out.append('1')
    if not CLEAN and rnd.random()<.01 and out: out.pop()
    return '('+','.join(out)+')'
def record(c):
    k=cls[c]; ls=k['lines']
    parts=[l for l in ls if l.startswith(('part ','wpart ','rpart '))]
    if k['cx'] and parts:
        ps={}
        for l in parts:
            w=l.split(' ',2); nm=w[1].split('/')[0]; sp=w[2] if len(w)>2 else ''
            sp=re.split(r'(?:^|\s)\|(?:nocheck|check)',sp)[0]
            ps[nm]=psplit(sp) or ps.get(nm,[])
        names=list(rnd.choice(k['cx']))
        if not CLEAN and rnd.random()<.03: rnd.shuffle(names)
        sh={v:s for s,v in SHORT.items()}
        use=not CLEAN and rnd.random()<.03
        return '( '+' '.join((sh.get(n,n) if use else n)+params(c,ps.get(n,[])) for n in names)+' )'
    spec=[l for l in ls if l.startswith('params ')]
    spec=psplit(spec[0][7:]) if spec else [f[0] for f in fields(c)]
    if c=='StepBasic_UncertaintyMeasureWithUnit' and rnd.random()<.3:
        return "( LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(LENGTH_MEASURE(%s),#1) UNCERTAINTY_MEASURE_WITH_UNIT('a',$) )"%real()
    n=k['step']
    if k['short'] and rnd.random()<.03: n=k['short']
    return (n or 'NOTHING')+params(c,spec)
SHORT={}
for c,k in cls.items():
    if k['short']: SHORT[k['short']]=k['step']
conc=[c for c in cls if (cls[c]['step'] or cls[c]['cx']) and not c.startswith('HeaderSection') and c not in('StepAP214_ExternallyDefinedClass','StepAP214_ExternallyDefinedGeneralProperty','StepAP214_RepItemGroup')]
TINY = r'''ISO-10303-21;
HEADER;
/* a comment, with 'quotes' and ( */
FILE_DESCRIPTION(('Open CASCADE Model','two'),'2;1');
FILE_NAME('Shape Model','2026-12-25T12:00:00',('Author'),('a \X2\00E4\X0\ b'),'x','y','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#10=CARTESIAN_POINT('',(0.,1.5E-07,-123.456789012345));
#20 = DIRECTION ( 'dir' , ( 0. , 0. , 1. ) ) ;
#30=DIRECTION('it''s',(1.,0.,0.));
#40=AXIS2_PLACEMENT3D('',#10,#20,$);
#50=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#60))
GLOBAL_UNIT_ASSIGNED_CONTEXT((#70,#80,#90))REPRESENTATION_CONTEXT('Context #1',
'3D Context with UNIT and UNCERTAINTY'));
#60=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#70,'distance_accuracy_value','confusion accuracy');
#70=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#80=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#90=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
#100=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#10,#10,#10),.UNSPECIFIED.,.F.,.F.)B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),
.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,0.707106781187,1.))REPRESENTATION_ITEM('nurbs'));
#110=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#10,#10),(#10,#10)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#120=TRIMMED_CURVE('',#100,(PARAMETER_VALUE(0.)),(#10,PARAMETER_VALUE(1.)),.T.,.PARAMETER.);
#130=EDGE_CURVE('',#140,#140,#100,.T.);
#140=VERTEX_POINT('a long name with blanks that does not fit into one line of seventy-two characters',#10);
#150=ORIENTED_EDGE('',*,*,#130,.F.);
#160=EDGE_LOOP('',(#150,#150));
#170=UNKNOWN_THING('x',(1,2.5,.T.),#160,$,*,LENGTH_MEASURE(5));
#180=PRODUCT('id','\X2\00DC00C4\X0\','\S\d',(#170));
ENDSEC;
END-ISO-10303-21;
'''
os.makedirs(folder,exist_ok=True)
made=[]
def save(name, text):
    p=f'{folder}/{name}.stp'
    with open(p,'wb') as f: f.write(text)
    made.append(text); print(p)
def every_class(more):
    "A record of every class, and a dozen of each class of `more`."
    global CLEAN, SQ, NB, PLACE
    NB=len(conc)+12*len(more); PLACE={c:[i+1] for i,c in enumerate(conc)}
    s="ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('x','y'),'2;1');\nFILE_NAME('n','t',('a',''),('b'),'c','d',$);\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n"
    CLEAN=True
    for i,c in enumerate(conc): s+='#%d=%s;\n'%(i+1,record(c))
    CLEAN=False
    for i,c in enumerate(c for c in more for _ in range(12)):
        # OCCT reads beyond the end of a grid of these that is not square.
        SQ=c in('StepVisual_ComplexTriangulatedFace','StepVisual_CubicBezierTriangulatedFace')
        s+='#%d=%s;\n'%(len(conc)+i+1,record(c))
    return (s+"ENDSEC;\nEND-ISO-10303-21;\n").encode('latin-1')
save('short',TINY.encode())
save('classes',every_class([]))
for n in range(rounds):
    for i in range(0,len(conc),20): save(f'classes_{n}_{i}',every_class(conc[i:i+20]))
bits=[b"'",b"(",b")",b",",b";",b"#",b"=",b"*",b"$",b"/*",b"*/",b"/",b"\n",b"\\",b"\0",b"\xe4",b"\xc3\xa4",b"&SCOPE",b"ENDSCOPE",b"ENDSCOPE /#1,#2/",b"ENDSEC;",b"DATA;",b"HEADER;",b"END-ISO-10303-21;",b"ENDSTEP;",b"STEP;",b"!X",b"!USER_TYPE",b"\"1F\"",b".T.",b".",b"E",b"-",b"+",b"1.5E",b"''",b"\\X2\\00E4",b"\\X0\\",b" ",b"((",b"))",b"A(",b"\r",b"\t",b"{",b"#1",b"#99999999999",b"1..2",b"ISO-1;",b"',"]
sources=made[2:]+[open(p,'rb').read() for p in sys.argv[5:]]
for n in range(damaged):
    t=bytearray(rnd.choice(sources) if sources and rnd.random()<.05 else made[0])
    for _ in range(rnd.choice([1,1,2,3,8,30])):
        i=rnd.randrange(len(t)+1); k=rnd.random()
        if k<.35: t[i:i]=rnd.choice(bits)
        elif k<.6: j=min(len(t),i+rnd.choice([1,1,1,2,5,40,400])); del t[i:j]
        elif k<.8 and i<len(t): t[i:i+1]=rnd.choice(bits)
        elif k<.9: j=min(len(t),i+rnd.choice([3,30,300])); q=rnd.randrange(len(t)+1); t[q:q]=t[i:j]
        elif i<len(t): t[i]=rnd.randrange(256)
        if not t: t=bytearray(b'x')
    save(f'damaged_{n}', bytes(t))
