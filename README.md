# Physics

Virtools 2.1 Physics building blocks and Physics Manager. The reference binary for this reconstruction is the Win32 version 2.1.0.9 shipped with Demolition Champions.

The manager GUID is `02B90B3D-518D34DF`. The behavior library GUID is `21992370-63737F6E`. The declaration sequence in [Physics.cpp](Physics.cpp) follows the original DLL. Each file in [Behaviors](Behaviors) defines the declaration, prototype, runtime function and any prototype callback for one building block.

[CKPhysicsManager.cpp](CKPhysicsManager.cpp) owns the IVP environment and registers parameter types. [PhysicsObject.cpp](PhysicsObject.cpp) constructs the bodies and writes poses back to Virtools. [PhysicsContactListener.cpp](PhysicsContactListener.cpp) records collisions after IVP computes the impact velocity. The manager steps in PreProcess.

[PhysicsCar.cpp](Behaviors/PhysicsCar.cpp) defines the behavior and its callback. [PhysicsVehicle](PhysicsVehicle.cpp) reads the car tables and handles the driving inputs. [PhysicsCarSystem.cpp](PhysicsCarSystem.cpp) releases the actuators and wheel locks in the real-wheel destructor. The IVP constructor calls the constraint initializer directly. [PhysicsRayCar](PhysicsRayCar.cpp) implements the raycast vehicle, including wheel placement, per-material grip, suspension, steering forces and body countertorque. [MotionController.cpp](Behaviors/MotionController.cpp) updates each controlled body's limits and target every frame. The vehicle state occupies 0xA8 bytes on Win32. Two unnamed 32-bit slots at 0x1C and 0x60 preserve the offsets of the gear ratios and steering limit. Hardware watchpoints on the original simulation thread showed no reads or writes to either slot during three full replays, one per vehicle. The host tests check both slots during driving, stopping and reset. The original declarations are unknown.

[PhysicsIVP.cmake](ivp/PhysicsIVP.cmake) selects the private IVP source files for Physics. When physics_RT already owns the IVP targets, these files compile into Physics without changing the shared archives. The Win32 real-wheel system occupies 0x144 bytes, its constraint solver 0xA8 and the ray car 0x6D8. The real-wheel constructor creates the constraints and springs once. IVP retains their registration order when contact changes cause the simulation unit to be rebuilt. This order affects rounding when several controllers have equal priority.

## Build

The NeMo2 revision used for the replay predates the Physics module. In that tree, add Physics to the building block lists in `cmake/NeMo2Modules.cmake` and `Source/BuildingBlocks/CMakeLists.txt` and declare its CK2_3D dependency in `cmake/NeMo2ModuleDependencies.json`.

From the NeMo2 root use the project's normal dependency setup and select `-DNEMO_MODULES=Physics`. Build target `Physics` for a loadable plugin. For a static build enable `-DNEMO_BUILD_STATIC=ON` and select `PhysicsStatic`. Choose either Physics or physics_RT for a statically linked host. Their public building block functions may have the same names.

Physics has no dependency on the physics_RT plugin, manager, callbacks or snapshots. Clone this repository recursively into `Source/BuildingBlocks/Physics`. The `ivp/upstream` submodule pins IVP and its libx87 dependency. CKPhysics supplies 17 private IVP translation units and local headers for the friction solver and car controllers. [PhysicsIVP.cmake](ivp/PhysicsIVP.cmake) selects these sources at build time. The pinned upstream submodule is unchanged. The replay results apply to this combination. To use a separate IVP checkout set `-DPHYSICS_IVP_SOURCE_DIR=<path>`. Geometry and environment support were adapted from the Apache-2.0 sources in physics_RT. See [LICENSE](LICENSE).

For a Virtools 2.1 host use the original Win32 SDK and a separate build directory.

```powershell
cmake -S Source/BuildingBlocks/Physics/tests/retail-host -B build/physics-vt21 -G "Visual Studio 17 2022" -A Win32 "-DSDK=C:/path/to/Virtools-SDK-2.1"
cmake --build build/physics-vt21 --config Release --target Physics physics_trace physics_catalog physics_manager physics_behaviors --parallel 1
```

Use `-DNEMO_X87=SOFT` or `-DNEMO_X87=OFF` for both the NeMo2 and Win32 SDK builds. `AUTO` leaves each library's settings in effect. The vehicle tests check acceleration, steering, automatic shifting, contact and settling in both modes. The collision tests check the pair, contact point, normal and impact. With emulation enabled the tests also compare the complete output against the original DLL.

The new plugin sources use C++98 syntax, engine containers and the global scope. The NeMo2 and IVP dependency headers require a newer compiler mode. The tested MSVC NeMo2 builds use C++17 mode.

## Differential tests

The reference DLL has SHA-256 `47D75B8A99D2919ADA7BAA84A4C64BD48440BE1EC9F1A7AD780D4DB4BF66BDD5`. Keep the original and candidate binaries in separate directories. Windows treats Physics.dll and physics.dll as the same filename in a single directory.

Run the Win32 test executables beside compatible CK2, VxMath and CKZlib libraries. Use a separate host process for each DLL.

```powershell
.\physics_catalog.exe $reference
.\physics_manager.exe $renderer $reference
.\physics_manager.exe $renderer $candidate
.\physics_trace.exe $renderer $reference --car > original-car.trace
.\physics_trace.exe $renderer $candidate --car > rebuilt-car.trace
python $tests/compare.py original-car.trace rebuilt-car.trace
```

Here `$renderer` is CK2_3D.dll and `$tests` is this module's tests directory. Use PowerShell 7 for UTF-8 output. The trace files contain a decimal frame number and six hexadecimal 32-bit fields. The catalog test enumerates 29 prototypes. [CheckTrace.cmake](tests/CheckTrace.cmake) checks reference digests. Put local reference traces in `tests/fixtures/<scenario>.trace` for per-frame diagnostics.

| Host argument | Fields after frame number | Status on Windows |
| --- | --- | --- |
| none | position XYZ, velocity XYZ | 120 frames matched |
| `--varied` | position XYZ, velocity XYZ | 120 frames matched |
| `--bounce` | position XYZ, velocity XYZ | 120 frames matched |
| `--collision` | event, object order, normal Y, speed Y, point Y, frontal shock | 120 frames matched |
| `--car` | position XYZ, speed, gear, RPM | 120 frames matched |
| `--car-defaults` | same fields with empty configuration tables | 120 frames matched |
| `--car-varied` | same fields with 5–29 ms steps, right turn and reverse input | 120 frames matched |
| `--car-ground` | same fields with a fixed ground mesh | 120 frames matched |
| `--car-contact` | same fields on a wider mesh through rollover and sustained chassis contact | 1,200 frames matched |

The 120-frame ground case lets the car leave the mesh. The extended case keeps it on the surface and exercises the vehicle exception in [friction energy removal](ivp/ivp_intern/ivp_friction.cxx) and rounding in the [force actuator](ivp/ivp_controller/ivp_actuator.cxx). For manual comparison keep `car-contact` in the reference filename so that `compare.py` requires all 1,200 frames.

The NeMo2 test build uses `-DNEMO_BUILD_TESTS=ON`. Build `physics_trace`, `physics_manager` and `physics_behaviors` and run `ctest --test-dir <build> -C Release -R "^physics_" --output-on-failure`. Select both dynamic modules with `"-DNEMO_MODULES=Physics;physics_RT"` to additionally check independent gravity and reset. All five car cases run by default with the other trace tests. With x87 emulation enabled, trace comparisons require exact bits without any frame offset.

### Building block behavior

[PhysicsBehaviorTest.cpp](tests/PhysicsBehaviorTest.cpp) exercises the 28 non-car blocks in 30 separate processes. [CheckBehaviors.cmake](tests/CheckBehaviors.cmake) compares their combined output to a digest generated with the Win32 reference DLL. The tests cover settings edits, activation masks, return codes, handle lifetime, physical properties, event iteration and 34 samples of position and speed. Each sample contains 14 binary32 values. Both arithmetic modes check the control flow and reject non-finite samples. The emulated mode also checks every sample bit.

Run the suite with `ctest --test-dir <build> -C Release -R "^physics_behaviors$" --no-tests=error --output-on-failure`. To inspect an individual case with either plugin, run `physics_behaviors.exe <renderer> <plugin> 20 0 0` for the collision tick test or `physics_behaviors.exe <renderer> <plugin> 3 0 1` for the two-point ball joint. The three arguments correspond to the declaration index, world anchor flag and alternate option in the test host.

The 2.1 two-point ball joint returns a null handle. A single-object collision query reads only the object's hits from the current main tick. A query for any two objects iterates the manager's hit list until the next physics step. Get Physics Properties reads the center from the stored polygon surface. A sphere has no such surface. The behavior writes the first five outputs before that lookup and leaves the center and both ports unchanged on failure.

Physicalize shortens a collision group longer than eight bytes in the source parameter itself. The original storage size stays the same. The IVP template and the object copy all eight bytes, including the last byte when the group has no terminator. Modify Physics Properties passes its input directly to IVP, which requires at most eight bytes. Get Physics Properties passes the object's group field directly to CK2 with strlen plus one. A full eight-byte group has no terminator in the field. The scan continues through following pointer fields until a zero byte. Output size and trailing bytes depend on the process address layout. The test checks the parameter against the live object's bytes and also checks shrinking and growing the same output.

The group setters retain the original invalid write when the input exceeds eight bytes. The mass-center query directly calls the stored surface manager. A sphere has no stored polygon surface. These paths can fault after updating earlier properties. There is no explicit exception generation or missing-surface return. Fault details depend on the compiler and platform.

Run `physics_behaviors <renderer> <plugin> --properties` against the rebuilt plugin to check full, short and empty strings on the same output. The MSVC host catches both faults and checks partial updates.

Use the CMake target for the NeMo2 Win32 host. A separately built x86 test harness exited before the first frame with frame pointer omission enabled. It passed with the project's `/Oy-` setting. The cause has not been isolated.

The trace results cover the Virtools 2.1 Win32 host and NeMo2 Windows x86 and x64 with software x87 arithmetic. The x64 static library was compiled separately. Platform coverage for the full race is documented below. Catalog equality covers the fields emitted by PhysicsCatalogTest. These checks cover the listed cases. They do not establish equivalence for every contact filter, controller callback, scene or rendering device.

### Physics Manager

[PhysicsManagerTest.cpp](tests/PhysicsManagerTest.cpp) runs against either DLL. It checks the manager callbacks, the two attributes, deferred world creation, the frame time limit and smoothing, precision restoration, body removal, parameter reset and surface chunks. The Win32 build checks the 0xE0-byte manager and the 0x34-byte Physics Object record. The manager uses the entity's attribute parameter to find its record. The fixed body supplies the world anchor.

The Win32 listener occupies 0x18 bytes. It stores a single array of 0x48-byte collision records. Each record holds the original normal, relative speed, double-precision contact point and both IVP object pointers. Physics Collision Event computes the impact and output direction when it reads a record. Each body keeps its own collision indices and a list of IVP object pointers for friction contacts or phantom membership.

The manager's raycast array holds the ray controllers themselves. Its last hash table contains spring endpoints for debug rendering. The two spring subclasses register their endpoints on construction and remove them on destruction. IVP releases attached controllers when their cores are deleted. The manager leaves the world's client data available to IVP applications.

Spring, constraint and motor parameters hold native controller pointers. They occupy four bytes on Win32 and eight on 64-bit NeMo2. Callers of older 64-bit builds that used integer handles should use pointer-sized storage for both reads and writes. The modify and destroy blocks read the input pointer directly. Destroy clears the source parameter and can clear matching aliases. Release the controller while its bodies and the world still exist.

Physics Car expects a non-null name on every child and all four wheels. It checks each name for FL, FR, BL and BR in that order. The first matching label selects the slot. A later child can replace the same slot. An empty string matches no label. Missing wheels and null names can cause an access violation during setup.

Physics Car keeps the car system in the behavior's local state. Off releases the system, then unphysicalizes the parts selected by the two mask bits. A behavior reset releases the system and leaves the bodies intact. The real-wheel subclass releases the actuators and wheel locks before the base destructor releases the solver.

Deleting a wheel or chassis can destroy the solver before the real-wheel system. A ray car survives wheel deletion and unregisters itself when its chassis core is destroyed. These events and a manager reset leave the behavior's local pointers unchanged. Reset the car behavior before destroying its parts or resetting the manager. Dispatching callbacks after IVP has released their targets can dereference stale pointers. Removing only the Physics Object attribute frees the record and material while the body remains in the world. Use UnPhysicalize to remove the body.

Run `physics_trace.exe <renderer> <plugin> --car-stop` with either DLL to check missing data arrays, settings edits in versions 1 through 3, eight-byte collision groups, the four stop masks, behavior reset and remaining anchors in both wheel modes. Both DLLs also support the `--car-lifetime` test. It covers entity deletion, direct attribute removal, both UnPhysicalize modes, wheel locks and behavior reset before world teardown. A direct attribute removal still allows the active car to request another frame. The test checks that return value before resetting the behavior.

An empty surface table produces no chunk. A nonempty table produces identifier `0x02B90B3D`, version 1 and a count of stored surfaces. Each stored entry contains its name and the compact IVP surface buffer. Runtime entries can leave the count at zero. Loading a duplicate name overwrites the table entry. Existing bodies continue to use the old geometry. Reset discards entries marked for rebuilding. Explicit deletion and scene clearing release only current entries.

**Allocation ownership on failure.** A failed Physicalize retains its object record and material. The vehicle's missing-body-mesh path also retains the material allocated before that lookup. Win32 heap snapshots cover missing and empty meshes, including context shutdown. The 29 behavior entry points were checked against the reference DLL. They use the registered manager directly.

**Known leak in the original and this reconstruction.** A displaced surface manager and its compact buffer remain allocated even when the old surface had no users. The Win32 host observed both allocations after context shutdown. Avoid repeated imports of the same name. Only delete a named surface once its bodies have been removed.

## Debug rendering

On Win32, pass an output file as the third argument to `physics_manager.exe`. The host uses a hidden window and driver zero. It captures four debug modes, then repeats modes 2 and 3 with a custom material and a rotated, scaled box. Each frame occupies 256 × 256 × 4 bytes. Compare captures on the same device.

```powershell
.\physics_manager.exe $renderer $reference original.raw
.\physics_manager.exe $renderer $candidate rebuilt.raw
cmake -E compare_files original.raw rebuilt.raw
```

## Demolition Champions replay

A Win32 CK2 host loaded cars.vmo and ran the original ROMOUNT scripts for three laps at 16 ms per step. The first 900 samples per vehicle also form a separate starting test. After the start, the recorder steered the player along the track curve and the game controlled both opponents. Playback supplies the recorded inputs and controller targets. Vehicle states are sampled from the running physics simulation.

The original DLL and the SDK build matched for all 12,232 frames, including all 36,696 calls to Physics Car. Each sample comprises six output fields and 18 internal fields. All checkpoints, rankings and the displayed player result matched through settlement. The game workspace holds the recording, traces and comparison commands under analysis/replay. The synthetic tests run without the game assets.

[PhysicsCollisionEvent.cpp](Behaviors/PhysicsCollisionEvent.cpp) stores the iterator and output order in the behavior's local data. The inside-group option applies to a group paired with an unrestricted object. Applying it to a single vehicle paired with its group suppressed damage at frame 693 even when the vehicle traces matched.

The first divergence at frame 706 came from the second body's pending angular velocity in [IVP_Friction_Solver::async_apply_impulse](ivp/ivp_intern/ivp_friction_solver.hxx). The original keeps the X and Y inertia products in x87 registers and rounds only Z to single precision before scaling by the impulse. Both [ivp_friction.cxx](ivp/ivp_intern/ivp_friction.cxx) and [ivp_friction_gaps.cxx](ivp/ivp_intern/ivp_friction_gaps.cxx) include the private solver header.

## ROMOUNT replay under NeMo2

[PhysicsRaceTest.cpp](tests/PhysicsRaceTest.cpp) loads CK2_3D and Physics into a fresh CKContext. It recreates the track and three vehicles from the original building block parameters. Each tick runs the manager and replays the recorded car inputs and motion targets in order. The host takes no reference trajectory as input. With emulation enabled [CheckRace.cmake](tests/CheckRace.cmake) compares both output files after the process exits, allowing only line ending differences.

Configure a desktop tests preset with `-DNEMO_MODULES=Physics -DNEMO_X87=SOFT -DPHYSICS_RACE_DIR=<absolute path to analysis/replay/romount>`. Build `physics_race` and run `ctest --test-dir <build> -C Release -R "^physics_romount$" --no-tests=error --output-on-failure`. If the fixture also contains `original.surfaces`, the host writes the three compact chassis surfaces in first-frame callback order. With SOFT the test compares every byte, including center of mass and radius. The fixture stays in the game workspace. The other tests work without it.

With `OFF`, the host checks callback order, controller returns, finite state, acceleration, track bounds and wheel contact. The recorded AI targets are fixed. Small trajectory differences after contact can cause an opponent to miss a turn and stay against a barrier. Use a fresh Win32 game run with live AI to check lap completion and scoring. A successful native arithmetic replay alone does not establish that all three cars finished.

The replay used IVP `8d3b2f8ea686543773eda3947a7aa09e1747c6e6` and libx87 `d9a74afe1fa9fa4d82edb8625c4dadbc828ca9fc`. Windows x86 and x64, Linux x64 under WSL2, Linux ARM64 under QEMU and Android arm64-v8a under the emulator's native bridge matched every sampled word. Commit `0f5cdfb` also matched every sampled word on Windows 11 ARM64, macOS x86_64 on Intel and macOS arm64 on a virtual Apple M2 Pro. Each hosted runner verified the architecture of the executable and both plugins. Neither Mac used Rosetta. Game scripts and scoring were checked separately in the original Win32 host.

At frame 11695 the first discrepancy on 64-bit builds was a one-ULP difference in the point-to-plane gap. [ivp_mindist_friction.cxx](ivp/ivp_intern/ivp_mindist_friction.cxx) follows the x87 evaluation order at RVA 0x37A0F through 0x37A6C. Both projections stay in registers through subtraction. Storing either projection too early changes the accumulated friction energy and the pressure at the right front wheel.
Convex and concave surface failures leave the physics precision selected. A failed convex conversion also retains its temporary point buffer. The vehicle's temporary surface-name helper deletes its previous buffer before looking up the next mesh and leaves that pointer unchanged when the mesh is absent. These paths follow the reference DLL, including its invalid-pointer and leak behavior. The properties test covers collinear convex and concave inputs and checks the retained control word.

## Source evidence

The reference PE has no debug directory and no RTTI class-name records. The two unused vehicle slots retain their Win32 offsets. Their original declarations, and the original names and file boundaries of reconstructed private helpers, cannot be recovered from the available binary. The current names describe their observed use.

NeMo2's VxMathCompiler.h must select CK2 API exports with CK_API. Selecting them with CK_PRIVATE_VERSION_VIRTOOLS marks API consumers as exporters on Windows and adds SDK class methods to the plugin export table. This correction belongs to the NeMo2 header. It does not change either physics implementation.
