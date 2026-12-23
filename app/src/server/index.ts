import { startServer } from "./app.ts";
import { config } from "./config.ts";
import { killPlaySync, stopPlay } from "./player.ts";
import { killControlSync } from "./control.ts";
import { killAllTrainingsSync, stopAllTrainings } from "./trainer.ts";

const { app } = await startServer();
console.log(`duck-menu api on http://${config.host}:${config.port}, rl repo ${config.rlDir}`);

const shutdown = () => {
  Promise.all([stopPlay(), stopAllTrainings()]).finally(() => { killControlSync(); return app.close(); }).finally(() => process.exit(0));
  setTimeout(() => { killPlaySync(); killAllTrainingsSync(); killControlSync(); process.exit(0); }, 20_000).unref();
};
process.on("SIGINT", shutdown);
process.on("SIGTERM", shutdown);
