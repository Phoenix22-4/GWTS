const {
  initializeTestEnvironment,
  assertFails,
  assertSucceeds,
} = require("@firebase/rules-unit-testing");
const { test, before, after, beforeEach } = require("node:test");
const fs = require("node:fs");

let testEnv;
const PROJECT_ID = process.env.GCP_PROJECT || "demo-no-project";
const ALICE_UID = "alice_driver_1";
const BOB_UID = "bob_driver_2";

const [emulatorHost, emulatorPortStr] = (process.env.FIRESTORE_EMULATOR_HOST || "127.0.0.1:8085").split(":");
const emulatorPort = parseInt(emulatorPortStr, 10);

function validCareerPayload(uid, createdAt, updatedAt) {
  return {
    uid,
    driverName: "ALEX MERCER",
    driverAge: 29,
    driverCountry: "GERMANY",
    hiringCompany: "EUROTRANS LOGISTICS",
    companyName: "MERCER HAULAGE",
    startingCity: "Metro Central",
    emblemId: 4,
    balanceEur: 180000,
    xp: 0,
    level: 1,
    jobsCompleted: 0,
    ownedMask: 16,
    activeVehicleClass: 0,
    worldX: -525.0,
    worldY: 14.0,
    worldZ: 210.0,
    worldYawDeg: 0.0,
    steeringMode: 2,
    pedalSwap: false,
    invertY: false,
    steeringSensitivity: 1.0,
    targetFpsMode: 1,
    cameraPassMode: 0,
    weatherPreset: 0,
    createdAt,
    updatedAt,
  };
}

before(async () => {
  const rules = fs.readFileSync("./firestore.rules", "utf8");
  testEnv = await initializeTestEnvironment({
    projectId: PROJECT_ID,
    firestore: {
      rules,
      host: emulatorHost,
      port: emulatorPort,
    },
  });
});

after(async () => {
  if (testEnv) {
    await testEnv.cleanup();
  }
});

beforeEach(async () => {
  if (testEnv) {
    await testEnv.clearFirestore();
  }
});

test("Unauthenticated user cannot read, list, create, or delete career saves", async () => {
  const unauthDb = testEnv.unauthenticatedContext().firestore();
  const created = new Date(Date.now() - 2000);
  await assertFails(unauthDb.collection("users").doc(ALICE_UID).collection("career").get());
  await assertFails(unauthDb.collection("users").doc(ALICE_UID).collection("career").doc("primary").get());
  await assertFails(
    unauthDb
      .collection("users")
      .doc(ALICE_UID)
      .collection("career")
      .doc("primary")
      .set(validCareerPayload(ALICE_UID, created, created))
  );
  await assertFails(unauthDb.collection("users").doc(ALICE_UID).collection("career").doc("primary").delete());
});

test("Authenticated owner can create, read, list, partial update, and reset-delete career save", async () => {
  const aliceDb = testEnv.authenticatedContext(ALICE_UID).firestore();
  const created = new Date(Date.now() - 10000);
  const docRef = aliceDb.collection("users").doc(ALICE_UID).collection("career").doc("primary");

  await assertSucceeds(docRef.set(validCareerPayload(ALICE_UID, created, created)));
  await assertSucceeds(docRef.get());
  await assertSucceeds(aliceDb.collection("users").doc(ALICE_UID).collection("career").get());

  await assertSucceeds(
    docRef.update({
      balanceEur: 194800,
      xp: 420,
      jobsCompleted: 1,
      worldX: -485.0,
      worldZ: 210.0,
      updatedAt: new Date(Date.now() - 1000),
    })
  );

  // Reset Progress delete allowed by owner
  await assertSucceeds(docRef.delete());
});

test("Authenticated user cannot read, list, modify, or delete another user's career save", async () => {
  const created = new Date(Date.now() - 10000);
  await testEnv.withSecurityRulesDisabled(async (ctx) => {
    await ctx
      .firestore()
      .collection("users")
      .doc(BOB_UID)
      .collection("career")
      .doc("primary")
      .set(validCareerPayload(BOB_UID, created, created));
  });

  const aliceDb = testEnv.authenticatedContext(ALICE_UID).firestore();
  await assertFails(aliceDb.collection("users").doc(BOB_UID).collection("career").get());
  await assertFails(aliceDb.collection("users").doc(BOB_UID).collection("career").doc("primary").get());
  await assertFails(
    aliceDb
      .collection("users")
      .doc(BOB_UID)
      .collection("career")
      .doc("primary")
      .update({ balanceEur: 999999, updatedAt: new Date(Date.now() - 1000) })
  );
  await assertFails(aliceDb.collection("users").doc(BOB_UID).collection("career").doc("primary").delete());
});

test("Schema validation rejects ghost fields, id poisoning, invalid age, future timestamps, and createdAt mutation", async () => {
  const aliceDb = testEnv.authenticatedContext(ALICE_UID).firestore();
  const created = new Date(Date.now() - 10000);
  const col = aliceDb.collection("users").doc(ALICE_UID).collection("career");

  // Ghost field rejected
  await assertFails(
    col.doc("ghost_test").set({
      ...validCareerPayload(ALICE_UID, created, created),
      isAdmin: true,
    })
  );

  // Stored "id" field rejected (@DocumentId parity)
  await assertFails(
    col.doc("id_test").set({
      id: "id_test",
      ...validCareerPayload(ALICE_UID, created, created),
    })
  );

  // Underage driver rejected
  await assertFails(
    col.doc("age_test").set({
      ...validCareerPayload(ALICE_UID, created, created),
      driverAge: 14,
    })
  );

  // Tampered future timestamp rejected
  await assertFails(
    col.doc("future_test").set(
      validCareerPayload(ALICE_UID, new Date(Date.now() + 60000), new Date(Date.now() + 60000))
    )
  );

  // Valid create, then attempt to tamper createdAt / uid on update
  await assertSucceeds(col.doc("primary").set(validCareerPayload(ALICE_UID, created, created)));
  await assertFails(
    col.doc("primary").update({
      createdAt: new Date(Date.now() - 500),
      updatedAt: new Date(Date.now() - 500),
    })
  );
  await assertFails(
    col.doc("primary").update({
      uid: BOB_UID,
      updatedAt: new Date(Date.now() - 500),
    })
  );
});
