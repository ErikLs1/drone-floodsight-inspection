// The page: choosing an area, starting the flight, and showing it while PX4 flies.
// Directions are PX4's: x = north, y = east, z = down.

import { Scene } from "/scene.js";

const el = (id) => document.getElementById(id);
const map = el("map");
const pen = map.getContext("2d");

let world, scene, townPicture;
let area; // south, west, north and east edge, in m
let route = [];
let mapPicture = null; // the photo map of the last flight, null before it
let flight = null; // the flight going on now

async function post(path, stop) {
  const body = JSON.stringify({ area, height: Number(el("height").value) });
  const answer = await fetch(path, { method: "POST", body, signal: stop }).catch((problem) => {
    if (problem.name === "AbortError") throw problem;
    throw new Error("The server doesn't answer. Is it still running in the terminal?");
  });
  if (!answer.ok) throw new Error((await answer.json()).problem);
  return answer;
}

function loadPicture(path) {
  return new Promise((done, failed) => {
    const picture = new Image();
    picture.onload = () => done(picture);
    picture.onerror = failed;
    picture.src = path;
  });
}

// ---------- the map ----------

// North is at the top of the map, east on the right.
const toPixel = (x, y) => [(y / world.size) * map.width, (1 - x / world.size) * map.height];

function toPlace(event) {
  const box = map.getBoundingClientRect();
  const limit = (value) => Math.min(Math.max(value, 0), 1) * world.size;
  return [limit(1 - (event.clientY - box.top) / box.height), limit((event.clientX - box.left) / box.width)];
}

function drawMap() {
  pen.clearRect(0, 0, map.width, map.height);
  pen.globalAlpha = flight || mapPicture ? 0.25 : 1;
  pen.drawImage(townPicture, 0, 0, map.width, map.height);
  pen.globalAlpha = 1;
  if (mapPicture) {
    pen.globalCompositeOperation = "lighten"; // what the drone hasn't seen is black, so the town stays visible there
    pen.drawImage(mapPicture, 0, 0, map.width, map.height);
    pen.globalCompositeOperation = "source-over";
  }

  const [left, top] = toPixel(area[2], area[1]);
  const [right, bottom] = toPixel(area[0], area[3]);
  pen.strokeStyle = "white";
  pen.lineWidth = 4;
  pen.strokeRect(left, top, right - left, bottom - top);

  pen.lineWidth = 2;
  pen.beginPath();
  route.forEach(([x, y]) => pen.lineTo(...toPixel(x, y)));
  pen.stroke();
  pen.fillStyle = "#f26b21";
  for (const [x, y] of route) dot(x, y, 5);

  if (flight?.frame) {
    pen.fillStyle = "#ffd21f";
    dot(flight.frame.position[0], flight.frame.position[1], 10);
  }
}

function dot(x, y, radius) {
  pen.beginPath();
  pen.arc(...toPixel(x, y), radius, 0, 2 * Math.PI);
  pen.fill();
}

let corner = null; // where dragging started
map.addEventListener("pointerdown", (event) => {
  if (flight) return;
  corner = toPlace(event);
  map.setPointerCapture(event.pointerId);
});
map.addEventListener("pointermove", (event) => {
  if (!corner) return;
  const [x, y] = toPlace(event);
  area = [Math.min(corner[0], x), Math.min(corner[1], y), Math.max(corner[0], x), Math.max(corner[1], y)];
  route = [];
  mapPicture = null;
  drawMap();
});
map.addEventListener("pointerup", () => {
  if (!corner) return;
  corner = null;
  plan();
});

// ---------- planning ----------

let plans = 0;
async function plan() {
  const number = ++plans; // a slow answer to an old question must not replace a newer one
  el("height-text").textContent = `${el("height").value} m`;
  try {
    const answer = await (await post("/plan")).json();
    if (number !== plans) return;
    route = answer;
    const [width, depth] = [area[3] - area[1], area[2] - area[0]].map(Math.round);
    const photos = route.length === 1 ? "1 photo" : `${route.length} photos`;
    showPlan(`${width} × ${depth} m, ${photos}`, false);
  } catch (problem) {
    if (number !== plans) return;
    route = [];
    showPlan(problem.message, true);
  }
  scene.showRoute(route);
  drawMap();
}

function showPlan(text, isProblem) {
  el("plan").textContent = text;
  el("plan").classList.toggle("problem", isProblem);
}

el("height").addEventListener("input", plan);

// ---------- flying ----------

el("fly").addEventListener("click", async () => {
  if (flight || !route.length) return;
  const mine = { id: Date.now(), stop: new AbortController(), photos: 0, frame: null };
  flight = mine;
  mapPicture = null;
  el("last-photo").hidden = true;
  scene.clearPath();
  if (el("follow").checked) scene.lookAtStart();
  showFlying(true);
  showPlan("Waiting for PX4 to start the motors…", false);
  try {
    await receive(await post("/fly", mine.stop.signal), mine);
    if (flight === mine) finish(`Survey finished: ${mine.photos} photos in ${clock(mine.frame?.time ?? 0)} minutes.`);
  } catch (problem) {
    if (flight === mine) finish(`The flight stopped: ${problem.message}`);
  }
});

// The server sends one line of JSON for every step, while PX4 flies.
async function receive(answer, mine) {
  const reader = answer.body.pipeThrough(new TextDecoderStream()).getReader();
  let rest = "";
  while (true) {
    const { done, value } = await reader.read();
    if (done) return;
    const lines = (rest + value).split("\n");
    rest = lines.pop();
    for (const line of lines) show(JSON.parse(line), mine);
  }
}

function show(event, mine) {
  if (flight !== mine) return;
  if (event.type === "problem") throw new Error(event.message);
  if (event.type === "photo") showPhoto(event.number, mine);
  if (event.type === "frame") {
    mine.frame = event;
    scene.showFrame(event);
    showNumbers(event, mine);
    drawMap();
  }
}

async function showPhoto(number, mine) {
  mine.photos = number;
  el("photo").src = `/pictures/photo-${number}?flight=${mine.id}`; // a new address, or the browser shows the old one
  el("photo-text").textContent = `Photo ${number} of ${route.length}. The top is north, where the nose points.`;
  el("last-photo").hidden = false;
  const picture = await loadPicture(`/pictures/map-${number}?flight=${mine.id}`);
  if (mine.photos !== number || (flight && flight !== mine)) return; // a newer one is already there
  mapPicture = picture;
  drawMap();
}

const clock = (time) => `${Math.floor(time / 60)}:${String(Math.floor(time % 60)).padStart(2, "0")}`;

function showNumbers(frame, mine) {
  el("time").textContent = clock(frame.time);
  el("photos").textContent = `${mine.photos} of ${route.length}`;
  el("altitude").textContent = `${(-frame.position[2]).toFixed(1)} m`;
  el("speed").textContent = `${frame.speed.toFixed(1)} m/s`;
  showPlan("PX4 is flying the survey.", false);
}

function showFlying(flying) {
  el("setup").hidden = flying;
  el("flight").hidden = !flying;
  el("map-hint").hidden = flying;
  el("map").classList.toggle("locked", flying);
  el("map-title").textContent = flying ? "The map the drone is making" : "Choose the area";
}

function finish(message) {
  flight.stop.abort();
  flight = null;
  scene.lookAtTown();
  showFlying(false);
  showPlan(message, false);
  drawMap();
}

el("stop").addEventListener("click", () => finish(`Flight stopped after ${flight.photos} photos. PX4 lands the drone.`));

// ---------- start ----------

let before = performance.now();
function tick(now) {
  const seconds = Math.min((now - before) / 1000, 1); // not more, after the page was hidden
  before = now;
  if (flight?.frame && el("follow").checked) scene.follow(flight.frame.position, seconds);
  scene.draw();
  requestAnimationFrame(tick);
}

async function start() {
  [world, townPicture] = await Promise.all([fetch("/world").then((answer) => answer.json()), loadPicture("/pictures/world")]);
  area = [0, 0, world.size, world.size];
  el("height").min = world.lowest;
  el("height").max = world.highest;
  scene = new Scene(el("scene"), world);
  el("loading").hidden = true;
  await plan();
  requestAnimationFrame(tick);
}

start().catch((problem) => {
  el("loading").textContent = `The neighbourhood didn't load: ${problem.message ?? "a picture is missing"}`;
});
