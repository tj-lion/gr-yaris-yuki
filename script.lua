-- Toyota GR Yaris "Yuki" GR-FOUR (Circuit Pack)
-- Привод: TYPE=FWD в drivetrain.ini (передняя ось жёстко на коробке, как в реальной машине),
-- а этот скрипт моделирует отбор момента на зад: раздатка -> муфта ITCC -> главная пара -> Torsen.
--   Раздатка 17/39, задняя пара 41/18: зад крутится на 0,72 % быстрее переда.
--   Момент муфты всегда идёт от быстрой стороны к медленной и не больше ёмкости, заданной ЭБУ.
-- Индексы колёс: 0 LF, 1 RF, 2 LR, 3 RR.

---------------------------------------------------------------- настройки
local REAR_OVERDRIVE = (39 / 17) * (18 / 41)      -- 1.00717; для «равноскоростной» раздатки поставить 1
local MODES = {
  -- clamp: сила сжатия муфты, Нм на задней оси. Это предел, а не доля момента:
  -- сколько уйдёт назад, решают скорости осей и сцепление колёс.
  [0] = { name = 'Normal', clamp = 600 },
  [1] = { name = 'Track',  clamp = 1200 },
  [2] = { name = 'Sport',  clamp = 2800 },        -- почти полная блокировка
}
-- Значения ниже в открытых источниках не найдены, это инженерные оценки:
local CAP_MAX     = 2800   -- Нм на задней оси, предел муфты
local CLAMP_IDLE  = 0.30   -- доля сжатия при отпущенном газе
local GAS_FULL    = 0.30   -- положение газа, с которого сжатие полное
local SLIP_START  = 0.03   -- пробуксовка переда относительно зада, с которой ЭБУ дожимает муфту
local SLIP_FULL   = 0.10   -- ... и полностью замыкает
local LAG_ON      = 0.06   -- с, постоянная времени включения
local LAG_OFF     = 0.03   -- с, выключения
local BRAKE_CAP   = 30     -- Нм, предел муфты на тормозе, чтобы не мешать ABS
local SYNC_RATE   = 700    -- Нм/с, рост предела после тормоза, пока задние колёса отстают от передних
local SYNC_FAST   = 5000   -- Нм/с, то же при полном газе или когда внутреннее колесо уже раскрутилось
local SYNC_SLIP   = 0.02   -- отставание зада от переда, ниже которого оси считаются выровненными
local SYNC_INNER  = 0.92   -- медленное заднее колесо к быстрому: выше этого оно уже раскрутилось
local REAR_BIAS   = 0.30   -- блокировка заднего Torsen (доля момента), TBR около 1.86
local REAR_PRELOAD = 10    -- Нм
-- iMT: подгазовка на понижении, пока выжато сцепление
local IMT_MAX_RPM = 7000   -- выше не раскручивать (отсечка 7200)
local IMT_RATE    = 12000  -- об/мин за секунду, скорость набора оборотов
local IMT_HOLD    = 0.80   -- сцепление, с которого передача считается включённой (1 = отпущено)
-- Задний стабилизатор: пункт REAR_BAR в сетапе. 0 сток (21 мм), 1-3 положения Whiteline BTR102Z.
-- Whiteline: положения равны сплошному прутку 23/24/25 мм. Их +115/155/200 % посчитаны к стоку 19 мм,
-- а у GR Yaris сток 21 мм (данные Toyota), поэтому множители (23/21)^4, (24/21)^4, (25/21)^4
local REAR_BAR    = { [0] = 1, 1.44, 1.71, 2.01 }
local LOG_CSV     = true   -- строки GRFOUR в логе CSP для проверки; после настройки поставить false

---------------------------------------------------------------- данные машины
local drv = ac.INIConfig.carData(car.index, 'drivetrain.ini')
local ratios = { [0] = drv:get('GEARS', 'GEAR_R', -3.256), [1] = 0 }
for i = 1, 6 do ratios[i + 1] = drv:get('GEARS', 'GEAR_' .. i, 1) end
local final = drv:get('GEARS', 'FINAL', 3.941)
local wheelInertia = ac.INIConfig.carData(car.index, 'tyres.ini'):get('REAR', 'ANGULAR_INERTIA', 1.5)

local susp = ac.INIConfig.carData(car.index, 'suspensions.ini')
local barFront, barRear = susp:get('ARB', 'FRONT', 22200), susp:get('ARB', 'REAR', 12300)
local okBar, barItem = pcall(ac.getScriptSetupValue, 'REAR_BAR')
if not okBar then barItem = nil end

---------------------------------------------------------------- состояние
local barPos                                      -- включённое положение заднего стабилизатора
local mode, lastExtraB = 0, car.extraB
local cap, iC, iD = 0, 0, 0
local syncCap = CAP_MAX                           -- временный предел муфты после торможения
local logT, tyreT = 0, 0
local drivenGear, imtTarget = 1, 0                -- передача, на которой ехали; цель iMT
local speedLimiter, limiterStart = 227, 225

local function clamp(x, a, b) return x < a and a or (x > b and b or x) end

local function resetState() syncCap = CAP_MAX; cap, iC, iD, drivenGear, imtTarget = 0, 0, 0, 1, 0 end

-- Фрикцион: момент, гасящий скольжение за несколько шагов, но не больше limit.
-- Пропорциональная часть + накопленная, поэтому замкнутая муфта держит момент без проскальзывания.
local function friction(slip, integral, limit, kLock)
  integral = clamp(integral + 0.05 * kLock * slip, -limit, limit)
  return clamp(integral + 0.30 * kLock * slip, -limit, limit), integral
end

-- iMT: сцепление выжато и включена передача ниже той, на которой ехали (через любую и через нейтраль).
-- Обороты поднимаются до нужных для новой передачи и держатся, пока сцепление не отпущено.
local function updateIMT(data, wFront, dt)
  local wasActive = imtTarget > 0
  imtTarget = 0
  if data.clutch >= IMT_HOLD then
    if data.gear >= 2 then drivenGear = data.gear end
    return
  end
  if data.gear < 2 or data.gear >= drivenGear then return end
  -- при торможении перед может подблокироваться, поэтому не ниже 95 % скорости машины
  local w = math.max(wFront, 0.95 * car.speedKmh / 3.6 / 0.318)
  local target = math.min(w * ratios[data.gear] * final * 60 / (2 * math.pi), IMT_MAX_RPM)
  if target < 1100 then return end
  imtTarget = target
  if not wasActive then ac.setMessage('iMT', (drivenGear - 1) .. ' > ' .. (data.gear - 1), nil, 1.5) end
  data.gas = math.max(data.gas, clamp(0.12 + (target - data.rpm) / 800, 0, 1))
  if data.clutch < 0.1 and data.rpm < target then
    ac.setEngineRPM(math.min(target, data.rpm + IMT_RATE * dt))
  end
end

-- Телеметрия для настройки. Только читает данные и на езду не влияет.
-- GRTYRE раз в секунду, по каждому колесу: температуры сердцевина/внутри/середина/снаружи, давление, развал, схождение, диск
-- GRDYN 10 раз в секунду: скорость, руль, рыскание, gX, gZ, газ, тормоз, углы увода, нагрузки и боковые силы колёс,
-- усилие на руле (физика, чистое, итоговое) и стабилизирующий момент передних шин
local function join(...)
  local out = {}
  for i = 1, select('#', ...) do out[i] = string.format('%.3f', tonumber((select(i, ...))) or -999) end
  return table.concat(out, ',')
end

local function logTyres()
  local p = {}
  for i = 0, 3 do
    local c = car.wheels[i]
    p[#p + 1] = join(c.tyreCoreTemperature, c.tyreInsideTemperature, c.tyreMiddleTemperature, c.tyreOutsideTemperature,
      c.tyrePressure, c.camber, c.toeIn, c.discTemperature)
  end
  p[#p + 1] = join(car.rideHeight[0], car.rideHeight[1], car.wheels[0].suspensionTravel, car.wheels[2].suspensionTravel)
  ac.log('GRTYRE,' .. car.lapCount .. ',' .. table.concat(p, ','))
end

local function logDynamics(data, pedal)
  local w, g = data.wheels, data.gForces
  ac.log('GRDYN,' .. join(data.speedKmh, car.steer, data.localAngularVelocity.y, g.x, g.z, pedal, data.brake,
    w[0].slipAngle, w[1].slipAngle, w[2].slipAngle, w[3].slipAngle,
    w[0].load, w[1].load, w[2].load, w[3].load, w[0].fy, w[1].fy, w[2].fy, w[3].fy,
    data.ffb, car.ffbPure, car.ffbFinal, w[0].mz, w[1].mz))
end

local function updateRearBar(data)
  local pos = clamp(math.floor((barItem and barItem.value or 0) + 0.5), 0, 3)
  local k = barRear * REAR_BAR[pos]
  if pos == barPos and math.abs(data.antirollBarRear - k) < 1 then return end
  ac.setAntirollBars(barFront, k)
  if pos ~= barPos then ac.log(string.format('GRBAR,%d,%.0f,%.0f', pos, barFront, k)) end
  barPos = pos
end

function script.reset() resetState() end

function script.update(dt)
  local data = ac.accessCarPhysics()

  -- Режимы, кнопка Extra B
  if car.extraB ~= lastExtraB then
    lastExtraB = car.extraB
    mode = (mode + 1) % 3
    ac.setMessage('Mode', MODES[mode].name)
  end
  data.controllerInputs[0] = mode
  local okArb, err = pcall(updateRearBar, data)    -- ошибка в меню не должна останавливать привод
  if not okArb then ac.debug('ARB error', tostring(err)) end

  if dt <= 0 then return end

  local w = data.wheels
  local wFront = 0.5 * (w[0].angularSpeed + w[1].angularSpeed)
  local wRear = 0.5 * (w[2].angularSpeed + w[3].angularSpeed)

  local pedal = data.gas                                          -- газ водителя, без подгазовки
  updateIMT(data, wFront, dt)

  -- Ограничитель скорости
  if car.speedKmh >= limiterStart then
    data.gas = math.min(data.gas, clamp(1 - (car.speedKmh - limiterStart) / (speedLimiter - limiterStart), 0, 1))
  end

  -- Момент на выходе коробки (на уровне осей). clutch: 1 = сцепление замкнуто
  local ratio = (ratios[data.gear] or 0) * final
  local driveT = data.engineTorque * ratio * clamp(data.clutch, 0, 1) ^ 1.5

  -- ЭБУ: сила сжатия муфты. От момента мотора не зависит
  local target = MODES[mode].clamp * (CLAMP_IDLE + (1 - CLAMP_IDLE) * clamp(pedal / GAS_FULL, 0, 1))
  local ref = math.max(math.abs(wRear), 10)
  local frontSpin = (math.abs(wFront) - math.abs(wRear)) / ref
  if pedal > 0.05 and data.brake < 0.05 then                  -- перед буксует: зажать сильнее
    local k = clamp((frontSpin - SLIP_START) / (SLIP_FULL - SLIP_START), 0, 1)
    target = target + (CAP_MAX - target) * k
  end
  if pedal < 0.05 and car.speedKmh < 3 then target = 60 end   -- на месте муфта почти отпущена
  -- На тормозе муфта почти отпущена. После него зажимается плавно, пока подторможенные задние колёса
  -- не догонят передние: иначе рывок на зад до 1100 Нм. Колёса выровнялись: обычная работа
  if data.brake > 0.05 then
    syncCap = BRAKE_CAP
  elseif syncCap < CAP_MAX then
    local lag = (wFront * REAR_OVERDRIVE - wRear) / math.max(math.abs(wFront), 10)
    local wMin, wMax = math.min(w[2].angularSpeed, w[3].angularSpeed), math.max(w[2].angularSpeed, w[3].angularSpeed, 1)
    -- газ и раскрутившееся колесо ускоряют зажатие, чтобы перед не сорвался в пробуксовку
    local rate = wMin / wMax > SYNC_INNER and SYNC_FAST or SYNC_RATE + (SYNC_FAST - SYNC_RATE) * clamp(pedal, 0, 1)
    syncCap = lag < SYNC_SLIP and CAP_MAX or math.min(syncCap + rate * dt, CAP_MAX)
  end
  target = math.min(target, syncCap)
  target = clamp(target, 0, CAP_MAX)
  cap = cap + (target - cap) * (1 - math.exp(-dt / (target > cap and LAG_ON or LAG_OFF)))
  if data.handbrake > 0.05 then cap, iC = 0, 0 end               -- ручник размыкает муфту

  -- Муфта. G — суммарная податливость двух осей по скорости
  local G = 1 / (2 * wheelInertia) + 1 / (2 * wheelInertia)
  local slip = wFront * REAR_OVERDRIVE - wRear
  local rearT
  rearT, iC = friction(slip, iC, cap, 1 / (dt * G))
  local frontT = -rearT * REAR_OVERDRIVE                          -- реакция на переднюю ось

  -- Задний Torsen: перенос момента от быстрого колеса к медленному
  local dRear = w[2].angularSpeed - w[3].angularSpeed
  local lockT
  lockT, iD = friction(dRear, iD, 0.5 * (REAR_PRELOAD + REAR_BIAS * math.abs(rearT)), wheelInertia / (2 * dt))

  ac.addElectricTorque(0, frontT * 0.5, true)
  ac.addElectricTorque(1, frontT * 0.5, true)
  ac.addElectricTorque(2, rearT * 0.5 - lockT, true)
  ac.addElectricTorque(3, rearT * 0.5 + lockT, true)

  if LOG_CSV then
    logT = logT + dt
    if logT >= 0.1 then
      logT = 0
      ac.debug('GR-FOUR: момент назад, Нм', rearT)
      ac.debug('GR-FOUR: ёмкость муфты, Нм', cap)
      ac.debug('GR-FOUR: момент от мотора, Нм', driveT)
      ac.debug('GR-FOUR: доля зада, %', math.abs(driveT) > 50 and 100 * rearT / driveT or 0)
      ac.debug('GR-FOUR: скольжение муфты, рад/с', slip)
      if math.abs(data.speedKmh) > 1 then
        ac.log(string.format('GRFOUR,%d,%d,%.1f,%.0f,%.3f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f,%.3f,%.0f',
          mode, data.gear, data.speedKmh, data.rpm, data.gas, data.brake, data.clutch, data.engineTorque, driveT, cap, rearT,
          w[0].angularSpeed, w[1].angularSpeed, w[2].angularSpeed, w[3].angularSpeed,
          w[0].fx, w[1].fx, w[2].fx, w[3].fx, data.steer, imtTarget))
        if car.index == 0 then
          pcall(logDynamics, data, pedal)                        -- ошибка в логе не должна останавливать привод
          tyreT = tyreT + 0.1
          if tyreT >= 1 then tyreT = 0; pcall(logTyres) end
        end
      end
    end
  end
end
