import * as THREE from 'three'
import { OrbitControls } from '/OrbitControls.js'
import { STLLoader } from '/STLLoader.js'

const V = THREE.Vector3
const $ = id => document.getElementById(id)
const axisColors = ['#ff827d', '#76e0b1', '#70adff']
const svgNS = 'http://www.w3.org/2000/svg'

function svg(parent, type, attrs) {
  const el = document.createElementNS(svgNS, type)
  for (const [key, value] of Object.entries(attrs)) el.setAttribute(key, value)
  parent.append(el)
  return el
}

// Smooth adjacent facets on the cylindrical shells without rounding the cut edges.
function finish(geometry, link) {
  const {position, normal} = geometry.attributes
  const groups = new Map()
  const colors = new Float32Array(position.count * 3)
  const shell = new THREE.Color(0xdee6ed)
  const cap = new THREE.Color(0x354354)
  const accent = new THREE.Color(0x58eed6)
  const steel = new THREE.Color(0x778696)
  const point = new V()
  geometry.computeVertexNormals()
  for (let i = 0; i < position.count; i++) {
    const key = point.fromBufferAttribute(position, i).toArray().map(x => Math.round(x * 1e6)).join('/')
    if (!groups.has(key)) groups.set(key, [])
    groups.get(key).push(i)
  }
  // Local lid planes in the project's JellyCAD link frames (metres).
  for (let i = 0; i < position.count; i += 3) {
    const distance = [0, 1, 2].map(k => {
      const {x, y, z} = point.fromBufferAttribute(position, i + k)
      return [0, z, z - .0706, y > .12 ? -z : -1, -y, y, 0][link]
    })
    let color = shell
    if (link === 6) color = steel
    else if (Math.max(...distance) > .0339) color = accent
    else if (Math.min(...distance) > .0316) color = cap
    else if (!link && position.getZ(i) > .024) color = cap
    for (let j = i; j < i + 3; j++) color.toArray(colors, j * 3)
  }
  const normals = normal.clone()
  const n = new V(), other = new V(), sum = new V()
  for (const indices of groups.values()) {
    for (const i of indices) {
      n.fromBufferAttribute(normal, i)
      sum.set(0, 0, 0)
      for (const j of indices) {
        other.fromBufferAttribute(normal, j)
        if (other.dot(n) > .85) sum.add(other)
      }
      sum.normalize().toArray(normals.array, i * 3)
    }
  }
  geometry.setAttribute('normal', normals)
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3))
  return geometry
}

// Thin painted rings on the recessed end covers. The flange is left uncovered.
function lidTrim(links) {
  const trim = new THREE.MeshBasicMaterial({color:0x5eead1, side:THREE.DoubleSide})
  const ring = new THREE.RingGeometry(.0282, .0296, 72)
  const covers = [
    [1, 0, 0, .03374, 0],
    [2, 0, 0, .10434, 0], [2, 0, .1904, .10434, 0],
    [3, 0, .1634, -.03374, 0],
    [4, 0, -.03374, .0706, Math.PI/2], [5, 0, .03374, .0706, Math.PI/2]
  ]
  for (const [link, x, y, z, angle] of covers) {
    const circle = new THREE.Mesh(ring, trim)
    circle.position.set(x, y, z)
    circle.rotation.x = angle
    links[link].add(circle)
  }
}

function studio(scene) {
  scene.add(new THREE.HemisphereLight(0xe1efff, 0x64738a, 1.4))
  const sun = new THREE.DirectionalLight(0xfff7ec, 2.35)
  sun.position.set(-.35, -.48, .9)
  sun.castShadow = true
  Object.assign(sun.shadow.camera, {left:-.6, right:.6, top:.6, bottom:-.6, near:.01, far:2})
  sun.shadow.mapSize.set(1536, 1536)
  sun.shadow.bias = -.00025
  sun.shadow.normalBias = .00048
  const rim = new THREE.DirectionalLight(0xa6d3ff, 2.3)
  rim.position.set(.45, .7, .65)
  scene.add(sun, rim)
  const grid = new THREE.Mesh(new THREE.PlaneGeometry(6, 6), new THREE.ShaderMaterial({
    transparent:true, depthWrite:false, side:THREE.DoubleSide,
    vertexShader:`
      varying vec2 p;
      void main() {
        p = position.xy;
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.);
      }`,
    fragmentShader:`
      varying vec2 p;
      float grid(float scale) {
        vec2 a = p / scale;
        vec2 lines = abs(fract(a - .5) - .5) / fwidth(a);
        return 1. - min(min(lines.x, lines.y), 1.);
      }
      void main() {
        float r = length(p);
        float a = (.15 * grid(.05) + .13 * grid(.25)) * exp(-2.3*r);
        float halo = (1.-smoothstep(0., fwidth(r)*1.6, abs(r-.092))) * .38;
        gl_FragColor = vec4(mix(vec3(.61,.74,.83),vec3(.26,.93,.81),step(.001,halo)), a+halo);
      }`
  }))
  const shadow = new THREE.Mesh(new THREE.PlaneGeometry(3, 3),
    new THREE.ShadowMaterial({opacity:.24, transparent:true, depthWrite:false}))
  shadow.receiveShadow = true
  shadow.renderOrder = 1
  scene.add(grid, shadow)
  return grid
}

export async function viewer(select) {
  const root = $('scene')
  const renderer = new THREE.WebGLRenderer({antialias:true, alpha:true})
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFSoftShadowMap
  root.append(renderer.domElement)
  const scene = new THREE.Scene()
  const grid = studio(scene)
  const camera = new THREE.PerspectiveCamera(30, 1, .008, 8)
  camera.up.set(0, 0, 1)
  camera.position.set(-.36, -.86, .54)
  const orbit = new OrbitControls(camera, renderer.domElement)
  orbit.minDistance = .15
  orbit.maxDistance = 2.7
  const loader = new STLLoader()
  const material = new THREE.MeshStandardMaterial({vertexColors:true, metalness:.18, roughness:.42})
  const links = await Promise.all(Array.from({length:7}, async (_, i) => {
    const geometry = await loader.loadAsync('/mesh/' + (i ? 'link' + i : 'base_link') + '.stl')
    const mesh = new THREE.Mesh(finish(geometry, i), material)
    mesh.castShadow = mesh.receiveShadow = true
    mesh.matrixAutoUpdate = false
    scene.add(mesh)
    return mesh
  }))
  lidTrim(links)
  const leaders = svg(root, 'svg', {id:'leaders'})
  // J1/J2 share an origin. Mark the individual housings along their drive axes.
  const anchors = [[0,0,-.018], [0,0,.104], [0,.1904,.104], [0,0,-.012], [0,0,.018], [0,0,0]]
  const offsets = [[-98,20],[94,22],[-114,-29],[-65,-67],[85,-66],[95,25]]
  let selected = -1, hasTags = true, previous = null
  const tags = anchors.map((_, i) => {
    const tag = document.createElement('button')
    tag.textContent = 'J' + (i + 1)
    tag.className = 'tag'
    tag.onclick = () => select(i)
    root.append(tag)
    const line = svg(leaders, 'polyline', {fill:'none'})
    const dot = svg(leaders, 'circle', {r:3.3, stroke:'#1a242b'})
    return {tag, line, dot}
  })
  const tripod = svg(root, 'svg', {id:'tripod', viewBox:'0 0 80 80'})
  const axes = axisColors.map((color, i) => {
    const line = svg(tripod, 'line', {x1:40, y1:40, stroke:color})
    const label = svg(tripod, 'text', {fill:color, stroke:'none', 'text-anchor':'middle'})
    label.textContent = 'XYZ'[i]
    return {line, label}
  })
  svg(tripod, 'circle', {cx:40, cy:40, r:3, fill:'#e0eaf4',stroke:'none'})

  function labels() {
    const {clientWidth:w, clientHeight:h} = root
    const scale = Math.min(1.4, w/590, h/415)
    const placed = []
    tags.forEach(({tag, line, dot}, i) => {
      const p = new V(...anchors[i]).applyMatrix4(links[i === 2 ? 2 : i+1].matrix).project(camera)
      const visible = hasTags && Math.max(Math.abs(p.x), Math.abs(p.y), Math.abs(p.z)) <= 1
      tag.hidden = !visible
      line.style.display = dot.style.display = visible ? '' : 'none'
      if (!visible) return
      const x = (p.x + 1) * w/2, y = (1 - p.y) * h/2
      const tx = THREE.MathUtils.clamp(x + offsets[i][0] * scale, 22, w - 22)
      let ty = THREE.MathUtils.clamp(y + offsets[i][1] * scale, 62, h - 66)
      for (const [px, py] of placed) {
        if (Math.abs(px-tx) < 44 && Math.abs(py-ty) < 30) ty = py + (ty > h/2 ? -31 : 31)
      }
      placed.push([tx, ty])
      tag.style.left = tx + 'px'
      tag.style.top = ty + 'px'
      tag.classList.toggle('selected', selected === i)
      line.setAttribute('points', [x,y,tx+(tx>x?-34:34),ty,tx,ty].join(' '))
      line.setAttribute('stroke', selected === i ? '#5ae3ce' : '#99aebfc9')
      dot.setAttribute('cx', x)
      dot.setAttribute('cy', y)
      dot.setAttribute('fill', selected === i ? '#5ae3ce' : '#d6e7f3')
    })
    axes.forEach(({line, label}, i) => {
      const v = new V().setComponent(i, 1).transformDirection(camera.matrixWorldInverse)
      line.setAttribute('x2', 40 + 24*v.x)
      line.setAttribute('y2', 40 - 24*v.y)
      label.setAttribute('x', 40 + 33*v.x)
      label.setAttribute('y', 44 - 33*v.y)
    })
  }

  function draw() {
    renderer.render(scene, camera)
    labels()
  }
  function fit() {
    const bounds = new THREE.Box3()
    links.forEach(mesh => bounds.expandByObject(mesh, true))
    bounds.getCenter(orbit.target)
    const size = bounds.getSize(new V())
    const span = Math.max(size.z + .28 * size.y, (size.x + .45*size.y)/camera.aspect)
    camera.position.copy(orbit.target).addScaledVector(new V(-.62,-1,.36).normalize(), span * 2.29)
    orbit.update()
    draw()
  }
  function resize() {
    const {clientWidth:w, clientHeight:h} = root
    if (!w || !h) return
    camera.aspect = w/h
    camera.updateProjectionMatrix()
    renderer.setSize(w, h)
    draw()
  }
  resize()
  new ResizeObserver(resize).observe(root)
  orbit.addEventListener('change', draw)
  $('center').onclick = fit
  $('tags').onclick = () => {
    hasTags = !hasTags
    $('tags').setAttribute('aria-pressed', hasTags)
    labels()
  }
  $('grid').onclick = () => {
    grid.visible = !grid.visible
    $('grid').setAttribute('aria-pressed', grid.visible)
    draw()
  }
  $('expand').onclick = () => $('view').classList.toggle('expanded')
  return (state, selection) => {
    const changed = !previous || state.angle.some((a,i) => a !== previous.angle[i])
    if (!changed && selected === selection) return
    selected = selection
    links.forEach((mesh, i) => {
      mesh.matrix.fromArray(state.transforms[i])
      mesh.matrixWorldNeedsUpdate = true
    })
    if (!previous || (previous.mode === 'sim') !== (state.mode === 'sim')) fit()
    else if (changed) draw()
    else labels()
    previous = state
  }
}
