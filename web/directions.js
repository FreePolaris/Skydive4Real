// Only the front camera shows projected base axes. Values are right, down and away.
const words = ['Right','Down-right','Down','Down-left','Left','Up-left','Up','Up-right'];

function drawVector(cell, [dx,dy,dz]) {
  const angle = Math.atan2(dy,dx) * 180 / Math.PI;
  const axial = Math.hypot(dx,dy) < .16;
  const lateral = axial ? '' : words[(Math.round(angle/45)+8)%8];
  const depth = Math.abs(dz) >= .35 ? (dz > 0 ? 'Away' : 'Closer') : '';
  const arrow = cell.querySelector('svg');
  arrow.style.display = axial ? 'none' : '';
  arrow.style.transform = 'rotate('+angle.toFixed(1)+'deg)';
  cell.querySelector('.motion').textContent = [lateral,depth].filter(Boolean).join(' · ') || 'Unknown';
}

export function createFrontGuide(virtual) {
  const panel = document.getElementById('frontGuide');
  panel.innerHTML = '<span class="subject">TCP motion</span>' +
    ['x','y','z'].map(axis =>
      '<span class="vector '+axis+'"><b>'+axis.toUpperCase()+'+</b>'+
      '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M3 12h18m-7-7 7 7-7 7"/></svg>'+
      '<span class="motion"></span></span>').join('') +
    '<span class="basis"><span class="date"></span></span>';
  const cells = [...panel.querySelectorAll('.vector')];
  const basis = panel.querySelector('.basis');
  basis.classList.toggle('estimate', !virtual);
  basis.append(virtual ? 'Virtual' : 'Estimate');
  panel.setAttribute('aria-label','Estimated TCP motion in the front view. Negative steps reverse the arrows.');
  return data=>{
    const axes = data?.front;
    const valid = Array.isArray(axes) && axes.length===3 &&
      axes.every(v=>Array.isArray(v) && v.length===3 && v.every(Number.isFinite)) &&
      (virtual || /^\d{4}-\d{2}-\d{2}$/.test(data.date));
    panel.hidden = !valid;
    panel.parentElement.classList.toggle('guided',valid);
    if(!valid) return;
    cells.forEach((cell,i)=>drawVector(cell,axes[i]));
    if(!virtual) basis.querySelector('.date').textContent = data.date.slice(5).replace('-','/')+' ';
  };
}
