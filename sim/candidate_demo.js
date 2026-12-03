(() => {
  const data = JSON.parse(document.querySelector('#candidate-demo-data').textContent);
  const dialog = document.querySelector('#candidate-demo');
  const canvas = document.querySelector('#demo-track');
  const ctx = canvas.getContext('2d');
  const title = document.querySelector('#demo-title');
  const result = document.querySelector('#demo-result');
  const direction = document.querySelector('#demo-direction');
  const speed = document.querySelector('#demo-speed');
  const seek = document.querySelector('#demo-time');
  const clock = document.querySelector('#demo-clock');
  const toggle = document.querySelector('#demo-play');
  const outcomes = {
    finished: '완주', timeout: '시간 초과', feedback_stop: '피드백 정지',
    fallen: '넘어짐', corner_limit: '코너 시도 한도', no_direction: '방향 판단 불가',
    recovery_exhausted: '복귀 시도 한도'
  };
  let candidate, replay, course, project;
  let time = 0, last = 0, animation = 0;

  function line(points, color, width) {
    ctx.beginPath();
    for (const [i, point] of points.entries()) {
      const [x, y] = project(point[0], point[1]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.stroke();
  }

  function draw() {
    ctx.fillStyle = '#e5e9e8';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    line(course, '#25343a', project.scale * data.tape_width_mm / 1000);
    const start = project(...course[0]);
    ctx.beginPath();
    ctx.arc(...start, 8, 0, 2 * Math.PI);
    ctx.fillStyle = '#bd5d16';
    ctx.fill();
    const next = replay.frames.findIndex(frame => frame[0] > time);
    const index = next < 0 ? replay.frames.length - 1 : Math.max(0, next - 1);
    const [t, x, y, angle] = replay.frames[index];
    const [end, nx, ny, nextAngle] = replay.frames[next < 0 ? index : next];
    const fraction = end > t ? (time - t) / (end - t) : 0;
    const xy = [x + (nx - x) * fraction, y + (ny - y) * fraction];
    const yaw = angle + Math.atan2(Math.sin(nextAngle - angle), Math.cos(nextAngle - angle)) * fraction;
    line([...replay.frames.slice(0, index + 1).map(frame => frame.slice(1, 3)), xy], '#00796e', 3);
    ctx.save();
    ctx.translate(...project(...xy));
    ctx.rotate(-yaw);
    ctx.beginPath();
    ctx.moveTo(13, 0);
    ctx.lineTo(-8, 8);
    ctx.lineTo(-5, 0);
    ctx.lineTo(-8, -8);
    ctx.closePath();
    ctx.fillStyle = '#00695d';
    ctx.fill();
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 2;
    ctx.stroke();
    ctx.restore();
    seek.value = time;
    clock.textContent = time.toFixed(1) + ' / ' + replay.seconds.toFixed(1) + '초';
  }

  function pause() {
    cancelAnimationFrame(animation);
    animation = 0;
    toggle.textContent = time >= replay.seconds ? '다시 재생' : '재생';
  }

  function tick(now) {
    time = Math.min(time + (now - last) / 1000 * Number(speed.value), replay.seconds);
    last = now;
    draw();
    if (time < replay.seconds) animation = requestAnimationFrame(tick);
    else pause();
  }

  function play() {
    if (time >= replay.seconds) time = 0;
    last = performance.now();
    toggle.textContent = '일시 정지';
    animation = requestAnimationFrame(tick);
  }

  function load() {
    if (replay) pause();
    const reversed = direction.value === '1';
    replay = data.runs.find(run => run.id === candidate && run.reverse === reversed);
    course = data.courses[Number(reversed)];
    const xs = course.map(point => point[0]), ys = course.map(point => point[1]);
    const left = Math.min(...xs), right = Math.max(...xs);
    const bottom = Math.min(...ys), top = Math.max(...ys);
    const scale = Math.min((canvas.width - 108) / (right - left), (canvas.height - 108) / (top - bottom));
    project = (x, y) => [canvas.width / 2 + (x - (left + right) / 2) * scale,
                         canvas.height / 2 - (y - (bottom + top) / 2) * scale];
    project.scale = scale;
    title.textContent = candidate + ' 주행 데모';
    result.textContent = (outcomes[replay.outcome] ?? replay.outcome) + ' · ' +
      replay.seconds.toFixed(1) + '초 · ' + replay.half_steps + '반걸음';
    seek.max = replay.seconds;
    time = 0;
    draw();
    play();
  }

  document.querySelector('#candidate-rows').addEventListener('click', event => {
    const button = event.target.closest('[data-replay]');
    if (!button) return;
    candidate = button.dataset.replay;
    direction.value = '0';
    dialog.showModal();
    load();
  });
  dialog.addEventListener('close', pause);
  direction.addEventListener('change', load);
  toggle.addEventListener('click', () => animation ? pause() : play());
  seek.addEventListener('input', () => {
    time = Number(seek.value);
    pause();
    draw();
  });
})();
