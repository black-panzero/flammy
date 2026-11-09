import SwiftUI
import UIKit

struct PlacesView: View {
    @Environment(AppModel.self) private var model
    @State private var naming = false
    @State private var newName = ""
    @State private var renaming: Place?
    @State private var renameText = ""

    var body: some View {
        List {
            Section {
                Button {
                    newName = ""
                    naming = true
                } label: {
                    HStack(spacing: Theme.Space.m) {
                        Image(systemName: "mappin.circle.fill")
                            .font(.title2)
                            .foregroundStyle(Theme.Palette.ember)
                        VStack(alignment: .leading, spacing: 2) {
                            Text("Save here")
                                .font(.body.weight(.semibold))
                                .foregroundStyle(Theme.Palette.text)
                            Text(trackingLine)
                                .font(.footnote)
                                .foregroundStyle(Theme.Palette.text2)
                        }
                        Spacer()
                        if model.places.isSaving { ProgressView() }
                    }
                    .frame(minHeight: 44)
                }
                .disabled(model.places.isSaving)
            }

            Section {
                if model.places.places.isEmpty {
                    VStack(alignment: .leading, spacing: Theme.Space.xs) {
                        Text("No places yet")
                            .font(.headline)
                        Text("Drive Flamy to a spot like the front door, then save it. You can then say \u{201C}go to the front door\u{201D} or \u{201C}check the front door.\u{201D}")
                            .font(.subheadline)
                            .foregroundStyle(Theme.Palette.text2)
                    }
                    .padding(.vertical, Theme.Space.s)
                } else {
                    ForEach(model.places.places) { place in
                        PlaceRow(place: place, thumbnail: model.places.thumbnail(for: place)) {
                            model.brain.run([.goTo(place: place.name)])
                            Haptics.tap()
                        }
                        .swipeActions(edge: .trailing) {
                            Button(role: .destructive) {
                                model.places.delete(place, perception: model.perception)
                            } label: { Label("Delete", systemImage: "trash") }
                            Button {
                                renameText = place.name
                                renaming = place
                            } label: { Label("Rename", systemImage: "pencil") }
                        }
                        .contextMenu {
                            Button { model.brain.run([.goTo(place: place.name)]) } label: { Label("Go here", systemImage: "location") }
                            Button { model.brain.run([.check(place: place.name, question: nil)]) } label: { Label("Check it", systemImage: "eye") }
                        }
                    }
                }
            } header: {
                if !model.places.places.isEmpty { Text("Places") }
            }
        }
        .listStyle(.insetGrouped)
        .scrollContentBackground(.hidden)
        .alert("Name this place", isPresented: $naming) {
            TextField("Front door", text: $newName)
            Button("Save") {
                let name = newName
                Task { await model.places.save(name: name, localization: model.localization, perception: model.perception) }
            }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text("Flamy remembers where it is standing now.")
        }
        .alert("Rename", isPresented: Binding(get: { renaming != nil }, set: { if !$0 { renaming = nil } })) {
            TextField("Name", text: $renameText)
            Button("Save") {
                if let place = renaming { model.places.rename(place, to: renameText) }
                renaming = nil
            }
            Button("Cancel", role: .cancel) { renaming = nil }
        }
    }

    private var trackingLine: String {
        switch model.localization.tracking {
        case .normal: "Saved with the camera's map of the room"
        case .limited: model.localization.trackingReason ?? "Saved from wheel odometry"
        case .none: model.perception.isRunning ? "Saved from wheel odometry" : "Camera off: saved from wheel odometry"
        }
    }
}

private struct PlaceRow: View {
    var place: Place
    var thumbnail: UIImage?
    var onGo: () -> Void

    var body: some View {
        Button(action: onGo) {
            HStack(spacing: Theme.Space.m) {
                Group {
                    if let thumbnail {
                        Image(uiImage: thumbnail).resizable().scaledToFill()
                    } else {
                        Theme.Palette.surface2.overlay(
                            Image(systemName: "photo").foregroundStyle(Theme.Palette.text2)
                        )
                    }
                }
                .frame(width: 56, height: 56)
                .clipShape(RoundedRectangle(cornerRadius: Theme.Radius.control, style: .continuous))

                VStack(alignment: .leading, spacing: 2) {
                    Text(place.name)
                        .font(.body.weight(.medium))
                        .foregroundStyle(Theme.Palette.text)
                    Text(place.frame == .vio ? "Mapped" : "Odometry")
                        .font(.footnote)
                        .foregroundStyle(Theme.Palette.text2)
                }
                Spacer()
                Image(systemName: "arrow.forward.circle")
                    .font(.title3)
                    .foregroundStyle(Theme.Palette.text2)
            }
        }
        .buttonStyle(.plain)
        .accessibilityLabel(place.name)
        .accessibilityHint("Sends Flamy there")
    }
}
