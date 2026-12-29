(() => {
  'use strict';

  const CAT_COLORS = {
    dock: '#38bdf8',
    room: '#10b981',
    kitchen: '#f472b6',
    corridor: '#f59e0b',
    door: '#a78bfa',
    wait: '#94a3b8',
  };

  const state = {
    mapId: 'cabin1',
    mapInfo: null,
    mapImg: null,
    graph: { map_id: 'cabin1', nodes: [], edges: [] },
    missionQueue: [],
    vda: { state: {}, visualization: {}, connection: {}, factsheet: {}, last_order: {} },
    health: {},
    scan: [],
    path: [],
    tool: 'tap',
    inspectorTab: 'state',
    edgeStartNode: null,
    dragPose: null,
    pan: { x: 0, y: 0, scale: 1.0, initialized: false },
    isPanning: false,
    panLast: { x: 0, y: 0 },
    paused: false,
    estop: false,
  };

  const $ = (id) => document.getElementById(id);
  const canvas = $('mapCanvas');
  const ctx = canvas.getContext('2d');

  function showToast(msg, isErr = false) {
    const t = $('toast');
    t.textContent = msg;
    t.style.borderColor = isErr ? '#ef4444' : '#38bdf8';
    t.classList.remove('hidden');
    clearTimeout(showToast._timer);
    showToast._timer = setTimeout(() => t.classList.add('hidden'), 3200);
  }

  async function api(url, opts = {}) {
    const res = await fetch(url, opts);
    const data = await res.json();
    if (!res.ok) {
      throw new Error(data.error || `HTTP ${res.status}`);
    }
    return data;
  }

  // ------------------------------------------------------------------
  // Coordinate transforms (World meters <-> Map PNG px <-> Canvas px)
  // ------------------------------------------------------------------
  function worldToMapPx(wx, wy) {
    if (!state.mapInfo) return { x: 0, y: 0 };
    const { resolution, origin_x, origin_y, height } = state.mapInfo;
    return {
      x: (wx - origin_x) / resolution,
      y: height - (wy - origin_y) / resolution,
    };
  }

  function mapPxToWorld(px, py) {
    if (!state.mapInfo) return { x: 0, y: 0 };
    const { resolution, origin_x, origin_y, height } = state.mapInfo;
    return {
      x: origin_x + px * resolution,
      y: origin_y + (height - py) * resolution,
    };
  }

  function worldToCanvas(wx, wy) {
    const mp = worldToMapPx(wx, wy);
    return {
      x: mp.x * state.pan.scale + state.pan.x,
      y: mp.y * state.pan.scale + state.pan.y,
    };
  }

  function canvasToWorld(cx, cy) {
    const mx = (cx - state.pan.x) / state.pan.scale;
    const my = (cy - state.pan.y) / state.pan.scale;
    return mapPxToWorld(mx, my);
  }

  function fitMapToCanvas() {
    if (!state.mapInfo) return;
    const rect = canvas.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const sx = (rect.width * 0.92) / state.mapInfo.width;
    const sy = (rect.height * 0.92) / state.mapInfo.height;
    state.pan.scale = Math.min(sx, sy);
    state.pan.x = (rect.width - state.mapInfo.width * state.pan.scale) / 2;
    state.pan.y = (rect.height - state.mapInfo.height * state.pan.scale) / 2;
    state.pan.initialized = true;
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.floor(rect.width * dpr));
    canvas.height = Math.max(1, Math.floor(rect.height * dpr));
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (!state.pan.initialized && state.mapInfo) fitMapToCanvas();
  }

  // ------------------------------------------------------------------
  // Map & Status Loading
  // ------------------------------------------------------------------
  async function loadMapAndStatus(mapId) {
    const q = mapId ? `?map_id=${encodeURIComponent(mapId)}` : '';
    const data = await api(`/api/status${q}`);
    state.mapId = data.map_id;
    state.mapInfo = data.map_info;
    state.graph = data.graph || { map_id: state.mapId, nodes: [], edges: [] };
    if (data.vda5050) state.vda = data.vda5050;
    if (data.health) state.health = data.health;

    // Populate map selector
    const sel = $('mapSelect');
    sel.innerHTML = '';
    (data.available_maps || [state.mapId]).forEach((m) => {
      const opt = document.createElement('option');
      opt.value = m;
      opt.textContent = m;
      if (m === state.mapId) opt.selected = true;
      sel.appendChild(opt);
    });

    // Load map PNG
    const img = new Image();
    img.onload = () => {
      state.mapImg = img;
      fitMapToCanvas();
      draw();
    };
    img.src = `/api/map.png?map_id=${encodeURIComponent(state.mapId)}&t=${Date.now()}`;

    renderRoomLists();
    updateHud();
  }

  // ------------------------------------------------------------------
  // Room Lists, Mission Queue, Kiosk Cards
  // ------------------------------------------------------------------
  function renderRoomLists() {
    const nodes = state.graph.nodes || [];
    const navNodes = nodes.filter((n) => n.category !== 'corridor' && n.category !== 'door');
    const displayNodes = navNodes.length ? navNodes : nodes;

    const listEl = $('roomList');
    listEl.innerHTML = '';
    const stopSel = $('missionStopSelect');
    stopSel.innerHTML = '';
    const kioskGrid = $('kioskRoomGrid');
    kioskGrid.innerHTML = '';

    nodes.forEach((n) => {
      const opt = document.createElement('option');
      opt.value = n.id;
      opt.textContent = n.name;
      stopSel.appendChild(opt);
    });

    displayNodes.forEach((n) => {
      const card = document.createElement('div');
      card.className = 'room-card';
      card.innerHTML = `
        <div>
          <div class="title" style="color:${CAT_COLORS[n.category] || '#f1f5f9'}">${escapeHtml(n.name)}</div>
          <div class="meta">${n.category} • (${n.x.toFixed(2)}, ${n.y.toFixed(2)})</div>
        </div>
        <div class="row gap-xs">
          <button class="btn btn-xs btn-ghost js-q">+ Queue</button>
          <button class="btn btn-xs btn-primary js-go">Go</button>
        </div>
      `;
      card.querySelector('.js-go').onclick = () => sendToRoom(n.id);
      card.querySelector('.js-q').onclick = () => {
        state.missionQueue.push({ target: n.id, name: n.name, action: 'confirmDelivery' });
        renderMissionQueue();
      };
      listEl.appendChild(card);

      // Kiosk Card
      const kc = document.createElement('div');
      kc.className = 'kiosk-card';
      kc.innerHTML = `
        <div>
          <h3>${escapeHtml(n.name)}</h3>
          <p>${escapeHtml(n.description || `Navigate autonomously to ${n.name}`)}</p>
        </div>
        <span class="go-pill">Go to ${escapeHtml(n.name)} →</span>
      `;
      kc.onclick = () => sendToRoom(n.id);
      kioskGrid.appendChild(kc);
    });
  }

  function renderMissionQueue() {
    const el = $('missionQueue');
    if (!state.missionQueue.length) {
      el.innerHTML = '<div class="muted">No stops queued yet.</div>';
      return;
    }
    el.innerHTML = '';
    state.missionQueue.forEach((item, idx) => {
      const row = document.createElement('div');
      row.className = 'queue-item';
      row.innerHTML = `
        <span>${idx + 1}. <strong>${escapeHtml(item.name || item.target)}</strong> ${item.action ? `(${item.action})` : ''}</span>
        <button class="btn btn-xs btn-ghost">✕</button>
      `;
      row.querySelector('button').onclick = () => {
        state.missionQueue.splice(idx, 1);
        renderMissionQueue();
      };
      el.appendChild(row);
    });
  }

  async function sendToRoom(nodeId, action = null) {
    try {
      const res = await api('/api/navigate/room', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ target: nodeId, map_id: state.mapId, action }),
      });
      state.vda.last_order = res.order;
      const pathStr = (res.summary && res.summary.path) ? res.summary.path.join(' → ') : nodeId;
      showToast(`VDA5050 Order dispatched: ${pathStr}`);
      updateHud();
    } catch (err) {
      showToast(`Navigation failed: ${err.message}`, true);
    }
  }

  async function sendInstant(actionType, parameters = {}) {
    try {
      await api('/api/vda5050/instant_action', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ actionType, parameters }),
      });
      showToast(`Sent InstantAction: ${actionType}`);
    } catch (err) {
      showToast(`InstantAction failed: ${err.message}`, true);
    }
  }

  // ------------------------------------------------------------------
  // HUD & VDA5050 Inspector Updates
  // ------------------------------------------------------------------
  function updateHud() {
    const connState = (state.vda.connection && state.vda.connection.connectionState) || 'OFFLINE';
    $('hudConn').textContent = connState;
    $('connDot').classList.toggle('online', connState === 'ONLINE');

    const st = state.vda.state || {};
    const h = state.health || {};
    $('hudMode').textContent = st.operatingMode || '--';
    $('hudScan').textContent = h.scan_hz != null ? `${h.scan_hz} Hz` : '-- Hz';
    const loc = st.agvPosition && st.agvPosition.localizationScore != null
      ? `${Math.round(st.agvPosition.localizationScore * 100)}%` : '--%';
    $('hudLoc').textContent = loc;
    $('hudPi').textContent = h.temp_c != null ? `${h.temp_c}°C` : (h.load_1m != null ? `L:${h.load_1m}` : 'OK');

    state.paused = Boolean(st.paused);
    state.estop = Boolean(h.estop || (st.safetyState && st.safetyState.eStop && st.safetyState.eStop !== 'NONE'));
    $('btnPause').textContent = state.paused ? 'Resume' : 'Pause';
    $('btnEstop').classList.toggle('active', state.estop);
    $('btnEstop').textContent = state.estop ? 'CLEAR E-STOP' : 'E-STOP';

    $('manualBadge').textContent = h.manual_active ? 'MANUAL' : (st.operatingMode || 'AUTO');
    $('confirmBanner').classList.toggle('hidden', !h.waiting_confirmation);

    $('stOrderId').textContent = st.orderId || 'Idle';
    $('stLastNode').textContent = st.lastNodeId || '--';
    const rem = (st.nodeStates || []).length;
    $('stRemaining').textContent = `${rem} node${rem === 1 ? '' : 's'}`;
    const vx = st.velocity ? Number(st.velocity.vx || 0).toFixed(2) : '0.00';
    $('stVelocity').textContent = `${vx} m/s`;

    // Kiosk status
    if (state.estop) {
      $('kioskStatus').textContent = 'EMERGENCY STOP ENGAGED';
      $('kioskStatus').style.color = '#ef4444';
    } else if (h.waiting_confirmation) {
      $('kioskStatus').textContent = 'Arrived — Tap Confirm Delivery Above';
      $('kioskStatus').style.color = '#10b981';
    } else if (st.driving && rem > 0) {
      const nextNode = st.nodeStates[st.nodeStates.length - 1];
      $('kioskStatus').textContent = `En Route → ${nextNode.nodeDescription || nextNode.nodeId}`;
      $('kioskStatus').style.color = '#38bdf8';
    } else {
      $('kioskStatus').textContent = 'Ready for Dispatch';
      $('kioskStatus').style.color = '#10b981';
    }

    // Inspector JSON
    let jsonObj = state.vda.state;
    if (state.inspectorTab === 'order') jsonObj = state.vda.last_order;
    else if (state.inspectorTab === 'factsheet') jsonObj = state.vda.factsheet;
    else if (state.inspectorTab === 'errors') jsonObj = { health: state.health, errors: st.errors || [] };
    $('vdaJsonView').textContent = JSON.stringify(jsonObj || {}, null, 2);

    const pos = (state.vda.visualization && state.vda.visualization.agvPosition) || st.agvPosition || {};
    const yawDeg = pos.theta != null ? Math.round((pos.theta * 180) / Math.PI) : 0;
    $('mapOverlayInfo').textContent =
      `Pose: (${Number(pos.x || 0).toFixed(2)}, ${Number(pos.y || 0).toFixed(2)}, ${yawDeg}°) • Tool: ${state.tool}`;
  }

  // ------------------------------------------------------------------
  // HTML5 Canvas Rendering (Map + Graph + LiDAR + Path + Robot)
  // ------------------------------------------------------------------
  function draw() {
    const rect = canvas.getBoundingClientRect();
    ctx.clearRect(0, 0, rect.width, rect.height);

    // 1. Map Image
    if (state.mapImg && state.mapInfo) {
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(
        state.mapImg,
        state.pan.x,
        state.pan.y,
        state.mapInfo.width * state.pan.scale,
        state.mapInfo.height * state.pan.scale
      );
    }

    // 2. Hybrid Node Graph Edges
    const nodesById = {};
    (state.graph.nodes || []).forEach((n) => { nodesById[n.id] = n; });

    (state.graph.edges || []).forEach((e) => {
      const a = nodesById[e.source];
      const b = nodesById[e.target];
      if (!a || !b) return;
      const pa = worldToCanvas(a.x, a.y);
      const pb = worldToCanvas(b.x, b.y);
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.stroke();

      // Speed label at midpoint
      const mx = (pa.x + pb.x) / 2;
      const my = (pa.y + pb.y) / 2;
      ctx.fillStyle = '#cbd5e1';
      ctx.font = '10px sans-serif';
      ctx.fillText(`${Number(e.max_speed || 0.25).toFixed(2)}m/s`, mx + 4, my - 4);
    });

    // 3. Planned Nav2 Path (only while an order has remaining nodes)
    const activeNodes = (state.vda.state && state.vda.state.nodeStates) || [];
    if (activeNodes.length > 0 && state.path && state.path.length > 1) {
      ctx.strokeStyle = '#34d399';
      ctx.lineWidth = 3;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      state.path.forEach((pt, idx) => {
        const cp = worldToCanvas(pt[0], pt[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // 4. Hybrid Graph Nodes
    (state.graph.nodes || []).forEach((n) => {
      const p = worldToCanvas(n.x, n.y);
      const color = CAT_COLORS[n.category] || '#10b981';
      const isEdgeStart = state.edgeStartNode && state.edgeStartNode.id === n.id;

      ctx.beginPath();
      ctx.arc(p.x, p.y, isEdgeStart ? 10 : 7, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = isEdgeStart ? '#ffffff' : '#0f172a';
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.font = '600 11px sans-serif';
      ctx.fillText(n.name, p.x + 10, p.y + 4);
    });

    // 5. Live LiDAR Scan Overlay
    if (state.scan && state.scan.length) {
      ctx.fillStyle = '#22d3ee';
      state.scan.forEach((pt) => {
        const cp = worldToCanvas(pt[0], pt[1]);
        ctx.fillRect(cp.x - 1.5, cp.y - 1.5, 3, 3);
      });
    }

    // 6. Live Robot Footprint (0.35m x 0.59m)
    const pos = (state.vda.visualization && state.vda.visualization.agvPosition)
      || (state.vda.state && state.vda.state.agvPosition);
    if (pos && state.mapInfo) {
      const rp = worldToCanvas(pos.x || 0, pos.y || 0);
      const pxPerM = state.pan.scale / state.mapInfo.resolution;
      ctx.save();
      ctx.translate(rp.x, rp.y);
      ctx.rotate(-(pos.theta || 0));

      // Footprint polygon from nav2_params
      const fx1 = 0.183 * pxPerM;
      const fx2 = -0.167 * pxPerM;
      const fy = 0.295 * pxPerM;
      ctx.fillStyle = 'rgba(56, 189, 248, 0.28)';
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.rect(fx2, -fy, fx1 - fx2, fy * 2);
      ctx.fill();
      ctx.stroke();

      // Heading arrow
      ctx.strokeStyle = '#fbbf24';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(Math.max(14, fx1 * 1.15), 0);
      ctx.stroke();
      ctx.restore();
    }

    // 7. Interactive Drag Arrow (nav_pose / init_pose)
    if (state.dragPose) {
      const a = worldToCanvas(state.dragPose.x1, state.dragPose.y1);
      const b = worldToCanvas(state.dragPose.x2, state.dragPose.y2);
      ctx.strokeStyle = state.tool === 'init_pose' ? '#f59e0b' : '#10b981';
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
  }

  // ------------------------------------------------------------------
  // Canvas Interaction (Zoom / Pan / Click / Drag)
  // ------------------------------------------------------------------
  function findNearestNode(wx, wy, maxDistM = 0.45) {
    let best = null;
    let bestD = maxDistM;
    (state.graph.nodes || []).forEach((n) => {
      const d = Math.hypot(wx - n.x, wy - n.y);
      if (d < bestD) { bestD = d; best = n; }
    });
    return best;
  }

  function pointToSegDist(px, py, ax, ay, bx, by) {
    const dx = bx - ax, dy = by - ay;
    const l2 = dx * dx + dy * dy;
    if (l2 === 0) return Math.hypot(px - ax, py - ay);
    const t = Math.max(0, Math.min(1, ((px - ax) * dx + (py - ay) * dy) / l2));
    return Math.hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  canvas.addEventListener('contextmenu', (e) => e.preventDefault());

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const cx = e.clientX - rect.left;
    const cy = e.clientY - rect.top;
    const factor = e.deltaY < 0 ? 1.15 : 0.87;
    const newScale = Math.max(0.2, Math.min(20.0, state.pan.scale * factor));
    state.pan.x = cx - ((cx - state.pan.x) / state.pan.scale) * newScale;
    state.pan.y = cy - ((cy - state.pan.y) / state.pan.scale) * newScale;
    state.pan.scale = newScale;
    draw();
  }, { passive: false });

  canvas.addEventListener('mousedown', (e) => {
    const rect = canvas.getBoundingClientRect();
    const cx = e.clientX - rect.left;
    const cy = e.clientY - rect.top;

    if (e.button === 1 || e.button === 2 || e.shiftKey) {
      state.isPanning = true;
      state.panLast = { x: e.clientX, y: e.clientY };
      return;
    }

    const w = canvasToWorld(cx, cy);
    if (state.tool === 'nav_pose' || state.tool === 'init_pose') {
      state.dragPose = { x1: w.x, y1: w.y, x2: w.x, y2: w.y };
      draw();
      return;
    }

    if (state.tool === 'tap') {
      const n = findNearestNode(w.x, w.y);
      if (n) sendToRoom(n.id);
      return;
    }

    if (state.tool === 'add_node') {
      const name = $('newNodeName').value.trim() || `Room ${(state.graph.nodes || []).length + 1}`;
      const cat = $('newNodeCat').value;
      const slug = name.toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_|_$/g, '') || `node_${Date.now()}`;
      let id = slug;
      let k = 2;
      const existing = new Set((state.graph.nodes || []).map((n) => n.id));
      while (existing.has(id)) { id = `${slug}_${k++}`; }
      state.graph.nodes.push({
        id, name, category: cat,
        x: Number(w.x.toFixed(3)), y: Number(w.y.toFixed(3)), yaw: 0.0,
        tolerance_xy: 0.25, wait_s: 0.0, description: '',
      });
      renderRoomLists();
      draw();
      showToast(`Added node "${name}" — click Save Graph to persist`);
      return;
    }

    if (state.tool === 'add_edge') {
      const n = findNearestNode(w.x, w.y, 0.6);
      if (!n) return;
      if (!state.edgeStartNode) {
        state.edgeStartNode = n;
        showToast(`Edge start: ${n.name}. Now click destination node.`);
      } else if (state.edgeStartNode.id !== n.id) {
        const speed = Number($('newEdgeSpeed').value || 0.22);
        const bidi = $('newEdgeBidi').checked;
        state.graph.edges.push({
          id: `${state.edgeStartNode.id}__${n.id}`,
          source: state.edgeStartNode.id,
          target: n.id,
          bidirectional: bidi,
          max_speed: speed,
          cost_factor: 1.0,
        });
        showToast(`Connected ${state.edgeStartNode.name} ↔ ${n.name}`);
        state.edgeStartNode = null;
      } else {
        state.edgeStartNode = null;
      }
      draw();
      return;
    }

    if (state.tool === 'delete') {
      const n = findNearestNode(w.x, w.y, 0.45);
      if (n) {
        state.graph.nodes = state.graph.nodes.filter((x) => x.id !== n.id);
        state.graph.edges = state.graph.edges.filter((e) => e.source !== n.id && e.target !== n.id);
        renderRoomLists();
        draw();
        showToast(`Removed node ${n.name}`);
        return;
      }
      const nodesById = Object.fromEntries((state.graph.nodes || []).map((x) => [x.id, x]));
      const before = state.graph.edges.length;
      state.graph.edges = state.graph.edges.filter((e) => {
        const a = nodesById[e.source], b = nodesById[e.target];
        if (!a || !b) return false;
        return pointToSegDist(w.x, w.y, a.x, a.y, b.x, b.y) > 0.25;
      });
      if (state.graph.edges.length < before) {
        draw();
        showToast('Removed edge');
      }
    }
  });

  window.addEventListener('mousemove', (e) => {
    if (state.isPanning) {
      state.pan.x += e.clientX - state.panLast.x;
      state.pan.y += e.clientY - state.panLast.y;
      state.panLast = { x: e.clientX, y: e.clientY };
      draw();
      return;
    }
    if (state.dragPose) {
      const rect = canvas.getBoundingClientRect();
      const w = canvasToWorld(e.clientX - rect.left, e.clientY - rect.top);
      state.dragPose.x2 = w.x;
      state.dragPose.y2 = w.y;
      draw();
    }
  });

  window.addEventListener('mouseup', async () => {
    state.isPanning = false;
    if (state.dragPose) {
      const { x1, y1, x2, y2 } = state.dragPose;
      state.dragPose = null;
      const yaw = (Math.hypot(x2 - x1, y2 - y1) > 0.1) ? Math.atan2(y2 - y1, x2 - x1) : 0.0;
      if (state.tool === 'init_pose') {
        await sendInstant('initPosition', { x: x1, y: y1, theta: yaw, mapId: state.mapId });
      } else if (state.tool === 'nav_pose') {
        try {
          await api('/api/navigate/pose', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ x: x1, y: y1, yaw, map_id: state.mapId }),
          });
          showToast(`Navigating to (${x1.toFixed(2)}, ${y1.toFixed(2)})`);
        } catch (err) {
          showToast(err.message, true);
        }
      }
      draw();
    }
  });

  // ------------------------------------------------------------------
  // UI Button Wiring & Teleop Hold
  // ------------------------------------------------------------------
  document.querySelectorAll('.tool-btn').forEach((btn) => {
    btn.onclick = () => {
      document.querySelectorAll('.tool-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.tool = btn.dataset.tool;
      state.edgeStartNode = null;
      updateHud();
    };
  });

  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.onclick = () => {
      document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
      state.inspectorTab = btn.dataset.tab;
      updateHud();
    };
  });

  $('btnViewOperator').onclick = () => {
    $('btnViewOperator').classList.add('active');
    $('btnViewKiosk').classList.remove('active');
    $('operatorView').classList.remove('hidden');
    $('kioskView').classList.add('hidden');
    resizeCanvas();
    draw();
  };

  $('btnViewKiosk').onclick = () => {
    $('btnViewKiosk').classList.add('active');
    $('btnViewOperator').classList.remove('active');
    $('kioskView').classList.remove('hidden');
    $('operatorView').classList.add('hidden');
  };

  $('mapSelect').onchange = (e) => loadMapAndStatus(e.target.value);
  $('btnFitMap').onclick = () => { fitMapToCanvas(); draw(); };

  $('btnSaveGraph').onclick = async () => {
    try {
      state.graph.map_id = state.mapId;
      const res = await api('/api/graph', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(state.graph),
      });
      state.graph = res.graph;
      renderRoomLists();
      draw();
      showToast(`Graph saved for ${state.mapId}`);
    } catch (err) {
      showToast(err.message, true);
    }
  };

  $('btnExportGeo').onclick = () => {
    window.open(`/api/graph/geojson?map_id=${encodeURIComponent(state.mapId)}`, '_blank');
  };

  $('btnAddStop').onclick = () => {
    const id = $('missionStopSelect').value;
    const node = (state.graph.nodes || []).find((n) => n.id === id);
    if (!node) return;
    state.missionQueue.push({
      target: id,
      name: node.name,
      action: $('missionActionSelect').value || null,
      wait_s: $('missionActionSelect').value === 'wait' ? 5.0 : 0.0,
    });
    renderMissionQueue();
  };

  $('btnClearMission').onclick = () => { state.missionQueue = []; renderMissionQueue(); };

  $('btnRunMission').onclick = async () => {
    if (!state.missionQueue.length) {
      showToast('Add at least one stop to the mission queue', true);
      return;
    }
    try {
      const res = await api('/api/navigate/mission', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ map_id: state.mapId, stops: state.missionQueue }),
      });
      state.vda.last_order = res.order;
      showToast(`Mission started (${res.summary.path.join(' → ')})`);
      updateHud();
    } catch (err) {
      showToast(err.message, true);
    }
  };

  $('btnPause').onclick = () => sendInstant(state.paused ? 'stopPause' : 'startPause');
  $('btnCancel').onclick = () => sendInstant('cancelOrder');
  $('btnEstop').onclick = () => sendInstant(state.estop ? 'clearEStop' : 'eStop');
  $('btnConfirmDelivery').onclick = () => sendInstant('confirmDelivery');
  $('btnReqState').onclick = () => sendInstant('stateRequest');
  $('btnReqFact').onclick = () => sendInstant('factsheetRequest');

  // Hold-to-drive teleop buttons
  let teleopTimer = null;
  function startTeleop(vx, omega) {
    stopTeleop(false);
    const send = () => fetch('/api/teleop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ vx, omega }),
    }).catch(() => {});
    send();
    teleopTimer = setInterval(send, 120);
  }
  function stopTeleop(sendZero = true) {
    if (teleopTimer) { clearInterval(teleopTimer); teleopTimer = null; }
    if (sendZero) {
      fetch('/api/teleop', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ vx: 0.0, omega: 0.0 }),
      }).catch(() => {});
    }
  }
  document.querySelectorAll('.pad-btn[data-vx]').forEach((btn) => {
    const vx = Number(btn.dataset.vx);
    const w = Number(btn.dataset.w);
    btn.addEventListener('mousedown', () => startTeleop(vx, w));
    btn.addEventListener('touchstart', (e) => { e.preventDefault(); startTeleop(vx, w); });
    btn.addEventListener('mouseup', () => stopTeleop(true));
    btn.addEventListener('mouseleave', () => stopTeleop(false));
    btn.addEventListener('touchend', () => stopTeleop(true));
  });
  $('btnPadStop').onclick = () => stopTeleop(true);

  function escapeHtml(str) {
    return String(str).replace(/[&<>"']/g, (c) => ({
      '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;',
    }[c]));
  }

  // ------------------------------------------------------------------
  // Live SSE Stream
  // ------------------------------------------------------------------
  function connectStream() {
    const es = new EventSource('/api/stream');
    es.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.vis) state.vda.visualization = msg.vis;
        if (msg.state) state.vda.state = msg.state;
        if (msg.conn) state.vda.connection = msg.conn;
        if (msg.health) state.health = msg.health;
        if (msg.scan) state.scan = msg.scan;
        if (msg.path) state.path = msg.path;
        if (!((state.vda.state && state.vda.state.nodeStates) || []).length) state.path = [];
        updateHud();
        draw();
      } catch (_) {}
    };
  }

  window.addEventListener('resize', () => { resizeCanvas(); draw(); });
  resizeCanvas();
  loadMapAndStatus().then(connectStream).catch((e) => showToast(e.message, true));
})();
