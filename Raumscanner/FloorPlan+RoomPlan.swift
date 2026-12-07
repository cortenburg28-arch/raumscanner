import RoomPlan

extension FloorPlan {
    init(room r: CapturedRoom) { self.init(r.walls, r.doors + r.openings, r.windows, r.floors) }
    init(structure s: CapturedStructure) { self.init(s.walls, s.doors + s.openings, s.windows, s.floors) }

    private init(_ walls: [CapturedRoom.Surface], _ doors: [CapturedRoom.Surface],
                 _ windows: [CapturedRoom.Surface], _ floors: [CapturedRoom.Surface]) {
        let seg = { (s: CapturedRoom.Surface) in segment(transform: s.transform, width: s.dimensions.x) }
        self.init(walls: walls.map(seg), doors: doors.map(seg), windows: windows.map(seg),
                  floors: floors.map { floorPolygon(transform: $0.transform, corners: $0.polygonCorners) })
    }
}
