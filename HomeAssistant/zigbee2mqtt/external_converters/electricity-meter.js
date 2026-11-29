import * as exposes from 'zigbee-herdsman-converters/lib/exposes';
import * as reporting from 'zigbee-herdsman-converters/lib/reporting';

const e = exposes.presets;
const ea = exposes.access;

// Номера Zigbee endpoint-ов на устройстве (должны совпадать с прошивкой)
const EP = {
    power: 10,
    energyDay: 11,
    energyNight: 12,
    clock: 13,
    dayStart: 14,
    nightStart: 15,
    impConst: 16,
    daySet: 17,
    nightSet: 18,
};

// --- Чтение (fromZigbee) ---
const fzLocal = {
    power: {
        cluster: 'genAnalogInput',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            if (msg.endpoint.ID === EP.power && msg.data.presentValue !== undefined) {
                return { power: msg.data.presentValue };
            }
        },
    },
    energy_day: {
        cluster: 'genAnalogInput',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            if (msg.endpoint.ID === EP.energyDay && msg.data.presentValue !== undefined) {
                return { energy_day: msg.data.presentValue };
            }
        },
    },
    energy_night: {
        cluster: 'genAnalogInput',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            if (msg.endpoint.ID === EP.energyNight && msg.data.presentValue !== undefined) {
                return { energy_night: msg.data.presentValue };
            }
        },
    },
};

// Пишем presentValue напрямую на нужный физический endpoint через meta.device
async function writeAnalogOutput(meta, epNumber, value) {
    const endpoint = meta.device.getEndpoint(epNumber);
    await endpoint.write('genAnalogOutput', { presentValue: value });
}

function parseHHMM(value) {
    const parts = String(value).split(':');
    if (parts.length !== 2) throw new Error('Ожидается формат ЧЧ:ММ');
    const hours = parseInt(parts[0], 10);
    const minutes = parseInt(parts[1], 10);
    if (isNaN(hours) || isNaN(minutes) ||
        hours < 0 || hours > 23 || minutes < 0 || minutes > 59) {
        throw new Error('Некорректное время');
    }
    return hours * 60 + minutes;
}

// --- Запись (toZigbee) ---
const tzLocal = {
    clock_hm: {
        key: ['clock_hm'],
        convertSet: async (entity, key, value, meta) => {
            await writeAnalogOutput(meta, EP.clock, parseHHMM(value));
            return { state: { clock_hm: value } };
        },
    },
    day_start: {
        key: ['day_start'],
        convertSet: async (entity, key, value, meta) => {
            await writeAnalogOutput(meta, EP.dayStart, parseHHMM(value));
            return { state: { day_start: value } };
        },
    },
    night_start: {
        key: ['night_start'],
        convertSet: async (entity, key, value, meta) => {
            await writeAnalogOutput(meta, EP.nightStart, parseHHMM(value));
            return { state: { night_start: value } };
        },
    },
    imp_const: {
        key: ['imp_const'],
        convertSet: async (entity, key, value, meta) => {
            const imp = Number(value);
            if (isNaN(imp) || imp <= 0) throw new Error('Ожидается положительное число');
            await writeAnalogOutput(meta, EP.impConst, imp);
            return { state: { imp_const: imp } };
        },
    },
    energy_day_set: {
        key: ['energy_day_set'],
        convertSet: async (entity, key, value, meta) => {
            const kwh = Number(value);
            if (isNaN(kwh) || kwh < 0) throw new Error('Ожидается неотрицательное число (кВт*ч)');
            await writeAnalogOutput(meta, EP.daySet, kwh);
            return { state: { energy_day_set: kwh } };
        },
    },
    energy_night_set: {
        key: ['energy_night_set'],
        convertSet: async (entity, key, value, meta) => {
            const kwh = Number(value);
            if (isNaN(kwh) || kwh < 0) throw new Error('Ожидается неотрицательное число (кВт*ч)');
            await writeAnalogOutput(meta, EP.nightSet, kwh);
            return { state: { energy_night_set: kwh } };
        },
    },
};

export default {
    zigbeeModel: ['CE2727U-Meter'],
    model: 'CE2727U-Meter',
    vendor: 'DIY',
    description: 'Custom energy meter with dual tariff',
    fromZigbee: [fzLocal.power, fzLocal.energy_day, fzLocal.energy_night],
    toZigbee: [
        tzLocal.clock_hm,
        tzLocal.day_start,
        tzLocal.night_start,
        tzLocal.imp_const,
        tzLocal.energy_day_set,
        tzLocal.energy_night_set,
    ],
    exposes: [
        e.numeric('power', ea.STATE).withUnit('W')
            .withDescription('Instantaneous Power (измеряется, вручную не задаётся)'),
        e.numeric('energy_day', ea.STATE).withUnit('kWh')
            .withDescription('Day Tariff Energy'),
        e.numeric('energy_night', ea.STATE).withUnit('kWh')
            .withDescription('Night Tariff Energy'),

        e.text('clock_hm', ea.STATE_SET)
            .withDescription('Set clock (format HH:MM)'),
        e.text('day_start', ea.STATE_SET)
            .withDescription('Day tariff start (format HH:MM)'),
        e.text('night_start', ea.STATE_SET)
            .withDescription('Night tariff start (format HH:MM)'),
        e.numeric('imp_const', ea.STATE_SET)
            .withDescription('Meter constant (impulses per kWh)'),

        e.numeric('energy_day_set', ea.STATE_SET).withUnit('kWh')
            .withDescription('Calibrate day tariff energy counter (kWh)'),
        e.numeric('energy_night_set', ea.STATE_SET).withUnit('kWh')
            .withDescription('Calibrate night tariff energy counter (kWh)'),
    ],

    // Ключевая часть: без этой функции Z2M никогда не настроит bind + attribute
    // reporting автоматически, и устройство не будет САМО слать отчёты координатору,
    // даже если presentValue меняется (ручное чтение Read при этом работает всегда,
    // т.к. не зависит от binding).
    configure: async (device, coordinatorEndpoint, logger) => {
        const epPower = device.getEndpoint(EP.power);
        const epDay = device.getEndpoint(EP.energyDay);
        const epNight = device.getEndpoint(EP.energyNight);

        await reporting.bind(epPower, coordinatorEndpoint, ['genAnalogInput']);
        await reporting.bind(epDay, coordinatorEndpoint, ['genAnalogInput']);
        await reporting.bind(epNight, coordinatorEndpoint, ['genAnalogInput']);

        await epPower.configureReporting('genAnalogInput', [{
            attribute: 'presentValue',
            minimumReportInterval: 1,
            maximumReportInterval: 60,
            reportableChange: 1,
        }]);
        await epDay.configureReporting('genAnalogInput', [{
            attribute: 'presentValue',
            minimumReportInterval: 5,
            maximumReportInterval: 300,
            reportableChange: 0.001,
        }]);
        await epNight.configureReporting('genAnalogInput', [{
            attribute: 'presentValue',
            minimumReportInterval: 5,
            maximumReportInterval: 300,
            reportableChange: 0.001,
        }]);
    },
};