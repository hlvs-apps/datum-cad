// 01 — user parameters, expressions, units, expression-function support, parameter
// names, createByString vs createByReal precision.
// Run with MCP.ExecuteTypeScript (inline-script contract: no import/export, `adsk`
// ambient, adsk.log / adsk.result captured). Standalone: makes its own document.
// Output: one line per probe: `expr | units => valid=… eval=<internal value> param=…`.
type Design = import('@adsk/fusion').adsk.fusion.Design;
type UserParameter = import('@adsk/fusion').adsk.fusion.UserParameter;

function run() {
  const app = adsk.core.Application.get();
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const design = app.activeProduct as Design;
  design.designType = adsk.fusion.DesignTypes.ParametricDesignType;
  const um = design.unitsManager;
  const ups = design.userParameters;
  const V = (e: string) => adsk.core.ValueInput.createByString(e);
  const out: any = { defaultLengthUnits: um.defaultLengthUnits, params: [], rows: [], names: [], real: [] };
  const show = (p: UserParameter) => p.name + ' = ' + p.expression + ' -> value ' + p.value + ' [' + p.unit + ']';

  // Plain parameters: createByString carries its own unit; the `units` argument is the
  // parameter's display unit ('' = unitless). value is INTERNAL: cm / rad.
  for (const [n, e, u] of [['w', '40 mm', 'mm'], ['wall', '3 mm', 'mm'], ['lean', '15 deg', 'deg'],
                           ['n', '4', ''], ['ratio', '0.35', ''], ['h', '-30 mm', 'mm']])
    out.params.push(show(ups.add(n, V(e), u, 'plain') as UserParameter));
  // Expression parameters referencing other parameters.
  for (const [n, e, u] of [['dd', 'w * 2 + 3 mm', 'mm'], ['inset', 'wall * tan(lean)', 'mm'],
                           ['pitch', 'w / n', 'mm'], ['half_lean', 'lean / 2', 'deg']])
    out.params.push(show(ups.add(n, V(e), u, 'derived') as UserParameter));
  // A driver change re-evaluates the dependents immediately.
  ups.itemByName('w')!.expression = '50 mm';
  out.params.push('after w = 50 mm: ' + show(ups.itemByName('dd')!) + '; ' + show(ups.itemByName('pitch')!));
  ups.itemByName('w')!.expression = '40 mm';

  // createByReal: the number is INTERNAL (cm / rad), and the stored expression (and the
  // value!) is ROUNDED to the display precision; createByString keeps 17 digits.
  for (const v of [4, Math.PI / 6, 1.234567891, 1 / 3, 2.5e-5]) {
    const unit = v === Math.PI / 6 ? 'deg' : 'mm';
    const p = ups.add('real' + out.real.length, adsk.core.ValueInput.createByReal(v), unit, '') as UserParameter;
    out.real.push('createByReal(' + v + ') [' + unit + '] -> ' + p.expression + ', value ' + p.value);
  }
  const pb = ups.add('bare', V('4'), 'mm', '') as UserParameter;
  out.real.push("createByString('4') [mm] -> " + pb.expression + ', value ' + pb.value);
  const ps = ups.add('str17', V('12.345678901234567 mm'), 'mm', '') as UserParameter;
  out.real.push("createByString('12.345678901234567 mm') -> " + ps.expression + ', value ' + ps.value);
  ps.value = 1.234567891;
  out.real.push('param.value = 1.234567891 -> ' + ps.expression + ', value ' + ps.value);

  // Function / operator / unit table.
  const cases: [string, string][] = [
    ['sin(30 deg)', ''], ['sin(lean)', ''], ['sin(30)', ''], ['sin(0.5 rad)', ''], ['cos(PI / 3)', ''],
    ['cos(PI / 3 * 1 rad)', ''], ['tan(45 deg)', ''], ['sin(1 mm)', ''],
    ['asin(0.5)', 'deg'], ['acos(0.5)', 'deg'], ['atan(1)', 'deg'], ['asin(1 mm)', 'deg'],
    ['atan(h / w)', 'deg'], ['atan2(1; 1)', 'deg'], ['atan2(1, 1)', 'deg'], ['atan2(h; w)', 'deg'],
    ['if(w > 0 mm; atan(h / w); if(w < 0 mm; atan(h / w) + 180 deg; 90 deg))', 'deg'],
    ['sqrt(2)', ''], ['sqrt(2) * w', 'mm'], ['sqrt(w * w)', 'mm'], ['sqrt(w)', 'mm'], ['sqrt(-1)', ''],
    ['abs(h)', 'mm'], ['min(w; wall)', 'mm'], ['max(w; wall)', 'mm'], ['min(w, wall)', 'mm'],
    ['max(w; h; 3 mm)', 'mm'], ['max(w; 1 deg)', 'mm'], ['min(lean; 10 deg)', 'deg'],
    ['floor(2.7)', ''], ['ceil(2.2)', ''], ['round(2.5)', ''], ['round(2.4)', ''],
    ['floor(w)', 'mm'], ['floor(w / 1 mm) * 1 mm', 'mm'], ['floor(w / 7 mm)', ''],
    ['PI', ''], ['pi', ''], ['2 * PI * w', 'mm'], ['E', ''], ['exp(1)', ''], ['ln(10)', ''], ['log(100)', ''],
    ['pow(2; 10)', ''], ['2 ^ 10', ''], ['sign(-2)', ''], ['hypot(3; 4)', ''], ['w % 7 mm', 'mm'], ['w mod 7 mm', 'mm'],
    ['if(w > wall; 1; 2)', ''], ['if(w == 40 mm; 1; 2)', ''], ['if(w <= 40 mm; 1; 2)', ''],
    ['(w > wall) ? 1 : 2', ''], ['iff(w > wall; 1; 2)', ''],
    ['w + 1 deg', 'mm'], ['w * w', 'mm^2'], ['w * w', 'mm'], ['w / wall', ''], ['n * 1 mm', 'mm'], ['n * w', 'mm'],
    ['w * lean', 'mm'], ['w * lean / 1 rad', 'mm'], ['lean / 1 rad', ''], ['lean / 1 deg', ''], ['lean * PI', 'deg'],
    ['360 deg / n', 'deg'], ['30 deg + 0.1 rad', 'deg'], ['1 in + 1 mm', 'mm'], ['w * 2 + 3', 'mm'], ['lean + 1', 'deg'],
    ['w * tan(90 deg)', 'mm'], ['w / 0', 'mm'], ['-w', 'mm'], ['w * -1', 'mm'], ['3mm', 'mm'],
    ['1e1 mm', 'mm'], ['1.5e-1 mm', 'mm'], ['1e-9 mm', 'mm'], ['1 um', 'mm'], ['1 micron', 'mm'],
    ['10 mm^2', 'mm^2'], ['2 N', 'N'], ['30 MPa', 'MPa'], ['5 g', 'kg'], ['1 s', 's'],
  ];
  let i = 0;
  for (const [expr, units] of cases) {
    let s = expr + ' | ' + units + ' => valid=' + um.isValidExpression(expr, units);
    try { s += ' eval=' + um.evaluateExpression(expr, units); } catch (e) { s += ' eval=ERR'; }
    try {
      const p = ups.add('f' + (i++), V(expr), units, '') as UserParameter;
      s += ' param=' + (p ? p.value + ' [' + p.expression + ']' : 'null');
    } catch (e) { s += ' param=ERR ' + String(e).replace('Error: GETLASTERROR: ', '').slice(0, 60); }
    out.rows.push(s);
  }

  // Parameter names Fusion rejects ('param name is not valid'): unit names, functions,
  // constants, keywords.
  const names = ('a b c d e f g h i j k l m n o p q r s t u v w x y z A B C D F G H J K L M N O P Q R S T U V W X Y Z ' +
    'ch fr pl pw pd px cd mx in ft yd mi mil nm um mm cm km dm rad deg grad rev sec min hr hz kg lb oz lbf ' +
    'Pa psi bar atm kN MPa GPa J ac ha ml gal pt qt ul dl len pitch depth width height angle count wall ' +
    'hole_d radius r_ x0 cos sin tan sqrt abs floor ceil round PI E if and or not true false w_2 _x ä a.b').split(' ');
  // (in a FRESH document, so no name collides with a parameter declared above)
  app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);
  const ups2 = (app.activeProduct as Design).userParameters;
  const bad: string[] = [];
  for (const nm of names) {
    try { const p = ups2.add(nm, V('1'), '', ''); if (!p) bad.push(nm + '(null)'); }
    catch (e) { bad.push(nm); }
  }
  out.names = { tested: names.length, invalid: bad };
  adsk.result = JSON.stringify(out);
}

run();
