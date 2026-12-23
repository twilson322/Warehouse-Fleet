// Looks for the cheapest warehouse that meets the page's target, with the same engine the page runs, and writes
// results/game.json. Usage: node tools/search_game.js <folder with fleet-engine.js>
const fs = require('fs');
const path = require('path');
const folder = path.resolve(process.argv[2]);
const game = {
  size: 28, seed: 1, target: 1500, countFrom: 10, countTo: 30, pace: 6, repairMinutes: 20, restartDelay: 5,
  prices: { robots: 30000, ports: 60000, chargers: 10000 },
};
// Fewer ports than FEWEST cannot serve the target however many robots there are, and more robots than MOST only cost more.
const FEWEST = { robots: 24, ports: 11, chargers: 4 };
const MOST = { robots: 48, ports: 20, chargers: 14 };

require(path.join(folder, 'fleet-engine.js'))({ wasmBinary: fs.readFileSync(path.join(folder, 'fleet-engine.wasm')) }).then(engine => {
  const price = w => w.robots * game.prices.robots + w.ports * game.prices.ports + w.chargers * game.prices.chargers;
  const rate = w => {
    engine._live_create(0, game.size, w.robots, w.ports, w.chargers, game.seed, 1, 10);
    engine._live_run(0, 60 * game.countTo);
    return engine._live_throughput(0, 60 * game.countFrom, 60 * game.countTo);
  };
  let cheapest = null;
  let tried = 0;
  for (let ports = FEWEST.ports; ports <= MOST.ports; ports++) {
    for (let chargers = FEWEST.chargers; chargers <= MOST.chargers; chargers += 2) {
      // More robots deliver more until the ports are full, so the fewest that meet the target can be bracketed.
      let [low, high] = [FEWEST.robots, MOST.robots];
      const affordable = cheapest ? Math.floor((price(cheapest) - 1 - ports * game.prices.ports - chargers * game.prices.chargers) / game.prices.robots) : high;
      high = Math.min(high, affordable);
      if (high <= low) continue;
      const meets = robots => { tried++; return rate({ robots, ports, chargers }) >= game.target; };
      if (!meets(high)) continue;
      while (high - low > 1) {
        const middle = Math.floor((low + high) / 2);
        if (meets(middle)) high = middle;
        else low = middle;
      }
      cheapest = { robots: high, ports, chargers };
      console.log(cheapest, price(cheapest), rate(cheapest));
    }
  }
  fs.writeFileSync('results/game.json', `${JSON.stringify({ ...game, cheapest: { ...cheapest, cost: price(cheapest), rate: rate(cheapest) }, tried }, null, 1)}\n`);
});
