// Multi-Vendor UI Profile Registry (Brand, Layout Shell, Terminology, Script Dialect)
// Adding a new robot manufacturer only requires adding a profile here + dialect rules in backend/dialects.py.

export const VENDORS = {
  doosan: {
    id: 'doosan',
    badge: 'OMX Field (DRL)',
    brandHtml: 'OMX <span class="accent">Field</span> Pendant',
    layout: 'field-tablet', // 'field-tablet' | 'left-rail' | 'top-tabs'
    scriptName: 'DRL Code',
    coordLabels: { Base: 'BASE', User: 'USER', Tool: 'TOOL' },
    poseLabels: { joint: 'posj', task: 'posx' },
    tabs: {
      home: 'Home',
      jog: 'Jog & Teach',
      task: 'Program',
      status: 'I/O & Motor',
      vision: 'Vision',
      params: 'Parameters',
      logs: 'Logs',
    },
  },
  hanwha: {
    id: 'hanwha',
    badge: 'Hanwha HCR',
    brandHtml: '<span class="accent">Hanwha</span> <strong>Rodi</strong>',
    layout: 'left-rail',
    scriptName: 'Rodi Script',
    coordLabels: { Base: 'BASE', User: 'USER', Tool: 'TOOL' },
    poseLabels: { joint: 'Joint', task: 'Linear' },
    tabs: {
      home: 'Overview',
      jog: 'Jog & Teach',
      task: 'Rodi Program',
      status: 'I/O Status',
      vision: 'Vision',
      params: 'Workcell Setup',
      logs: 'Event Log',
    },
  },
  ur: {
    id: 'ur',
    badge: 'Universal Robots',
    brandHtml: '<span class="accent">UR</span> <strong>PolyScope</strong>',
    layout: 'top-tabs',
    scriptName: 'URScript',
    coordLabels: { Base: 'Base', User: 'User', Tool: 'Tool' },
    poseLabels: { joint: 'q[...]', task: 'p[...]' },
    tabs: {
      home: 'Robot',
      jog: 'Move',
      task: 'Program',
      status: 'I/O',
      vision: 'Vision',
      params: 'Installation',
      logs: 'Log',
    },
  },
  hyundai: {
    id: 'hyundai',
    badge: 'Hyundai Hi6',
    brandHtml: '<span class="accent">Hyundai</span> <strong>Hi6 TP</strong>',
    layout: 'top-tabs',
    scriptName: 'HRScript',
    coordLabels: { Base: 'BASE', User: 'USER', Tool: 'TOOL' },
    poseLabels: { joint: 'Joint', task: 'Cart' },
    tabs: {
      home: 'Home',
      jog: 'Jog',
      task: 'Program',
      status: 'I/O',
      vision: 'Vision',
      params: 'Setup',
      logs: 'Alarm Log',
    },
  },
  neuromeka: {
    id: 'neuromeka',
    badge: 'Neuromeka',
    brandHtml: '<span class="accent">Indy</span> <strong>Conty</strong>',
    layout: 'left-rail',
    scriptName: 'Indy Script',
    coordLabels: { Base: 'Base', User: 'RefFrame', Tool: 'TCP' },
    poseLabels: { joint: 'q', task: 'p' },
    tabs: {
      home: 'Status',
      jog: 'Direct/Jog',
      task: 'Task',
      status: 'I/O',
      vision: 'Vision',
      params: 'Config',
      logs: 'Logs',
    },
  },
  rainbow: {
    id: 'rainbow',
    badge: 'Rainbow RB',
    brandHtml: '<span class="accent">Rainbow</span> <strong>RB UI</strong>',
    layout: 'left-rail',
    scriptName: 'RB Script',
    coordLabels: { Base: 'Global', User: 'User', Tool: 'Local' },
    poseLabels: { joint: 'Joint', task: 'TCP' },
    tabs: {
      home: 'Home',
      jog: 'Jog',
      task: 'Make',
      status: 'I/O',
      vision: 'Vision',
      params: 'Setup',
      logs: 'Log',
    },
  },
};

export function getVendorProfile(id) {
  return VENDORS[id] || VENDORS.doosan;
}

export function applyVendorProfile(id) {
  const p = getVendorProfile(id);
  document.documentElement.setAttribute('data-vendor', p.id);
  document.documentElement.setAttribute('data-layout', p.layout);

  // Update brand logos & badge
  const badge = document.getElementById('vendorBadgeName');
  if (badge) badge.textContent = p.badge;
  document.querySelectorAll('[data-vbrand]').forEach((el) => {
    el.innerHTML = p.brandHtml;
  });

  // Update tab labels
  document.querySelectorAll('[data-tab-label]').forEach((el) => {
    const key = el.dataset.tabLabel;
    if (p.tabs[key]) el.textContent = p.tabs[key];
  });

  // Update coordinate labels
  document.querySelectorAll('[data-coord-label]').forEach((el) => {
    const key = el.dataset.coordLabel;
    if (p.coordLabels[key]) el.textContent = p.coordLabels[key];
  });

  // Update pose / script labels
  document.querySelectorAll('[data-vlabel]').forEach((el) => {
    const key = el.dataset.vlabel;
    if (key === 'scriptName') el.textContent = p.scriptName;
    if (key === 'copyJoint') el.textContent = `⎘ Copy ${p.poseLabels.joint}`;
    if (key === 'copyTask') el.textContent = `⎘ Copy ${p.poseLabels.task}`;
  });

  return p;
}
