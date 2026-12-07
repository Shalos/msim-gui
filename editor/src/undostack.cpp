#include "undostack.h"

#include <algorithm>

namespace mse::editor
{
    namespace
    {
        uint64_t valueBytes(const FieldValue& value)
        {
            uint64_t bytes = sizeof(FieldValue);
            if(const std::string* text = std::get_if<std::string>(&value))
            {
                bytes += text->size();
            }
            else if(const PropertyList* list = std::get_if<PropertyList>(&value))
            {
                for(const Property& property : *list)
                {
                    bytes += sizeof(Property) + property.Name.size();
                    if(const std::string* propertyText = std::get_if<std::string>(&property.Value))
                    {
                        bytes += propertyText->size();
                    }
                }
            }
            return bytes;
        }

        // Estimates the memory a JSON value holds without formatting it into a temporary string.
        uint64_t jsonBytes(const Json& value, uint32_t depth)
        {
            if(depth > MaxJsonDepth)
            {
                return sizeof(Json);
            }
            if(const Json::string_t* text = value.get_ptr<const Json::string_t*>())
            {
                return sizeof(Json) + 4 * (text->size() + 2);
            }
            if(value.is_array())
            {
                uint64_t bytes = sizeof(Json) + 8;
                for(const Json& item : value)
                {
                    bytes += jsonBytes(item, depth + 1);
                }
                return bytes;
            }
            if(value.is_object())
            {
                uint64_t bytes = sizeof(Json) + 8;
                for(auto member = value.begin(); member != value.end(); ++member)
                {
                    bytes += 4 * (member.key().size() + 3) + jsonBytes(member.value(), depth + 1);
                }
                return bytes;
            }
            return sizeof(Json) + 16;
        }
    }

    uint64_t estimateEditBytes(const SceneEdit& edit)
    {
        uint64_t bytes = sizeof(SceneEdit) + edit.Component.size() + edit.Field.size() + valueBytes(edit.Before) + valueBytes(edit.After);
        bytes += (edit.SelectionBefore.size() + edit.SelectionAfter.size()) * sizeof(Uuid);
        for(const Json* value : {&edit.Data, &edit.EditorBefore, &edit.EditorAfter, &edit.StatesBefore, &edit.StatesAfter})
        {
            if(!value->is_null())
            {
                bytes += jsonBytes(*value, 0);
            }
        }
        return bytes;
    }

    namespace
    {
        // True if the record changes something a model file holds.
        bool changesDocument(const UndoRecord& record)
        {
            for(const SceneEdit& edit : record.Edits)
            {
                if(edit.Kind != EditKind::SELECTION)
                {
                    return true;
                }
            }
            return false;
        }

        // True if the record changes what a simulation reads: the entities, their components, the settings, or the
        // active start state - not only the selection, editor data, or non-start state snapshots.
        bool changesModel(const UndoRecord& record)
        {
            for(const SceneEdit& edit : record.Edits)
            {
                if(edit.Kind == EditKind::STATES)
                {
                    if(edit.AffectsStartState)
                    {
                        return true;
                    }
                    continue;
                }
                if(edit.Kind != EditKind::SELECTION && edit.Kind != EditKind::EDITOR_DATA)
                {
                    return true;
                }
            }
            return false;
        }
    }

    UndoStack::UndoStack(uint32_t maxRecords, uint64_t maxBytes)
        : mMaxRecords(std::max<uint32_t>(maxRecords, 1)),
          mMaxBytes(maxBytes)
    {
    }

    void UndoStack::Push(UndoRecord record)
    {
        //what could be redone is gone once something new happens
        while(mRecords.size() > mPosition)
        {
            mBytes -= mRecords.back().Bytes;
            mRecords.pop_back();
        }
        if(!record.MergeKey.empty() && !mRecords.empty() && mRecords.back().MergeKey == record.MergeKey)
        {
            UndoRecord& top = mRecords.back();
            mBytes -= top.Bytes;
            for(SceneEdit& edit : record.Edits)
            {
                SceneEdit* same = nullptr;
                if(edit.Kind == EditKind::FIELD)
                {
                    for(SceneEdit& existing : top.Edits)
                    {
                        if(existing.Kind == EditKind::FIELD && existing.Entity == edit.Entity && existing.Component == edit.Component && existing.Field == edit.Field)
                        {
                            same = &existing;
                        }
                    }
                }
                if(edit.Kind == EditKind::EDITOR_DATA)
                {
                    for(SceneEdit& existing : top.Edits)
                    {
                        if(existing.Kind == EditKind::EDITOR_DATA && existing.Field == edit.Field)
                        {
                            same = &existing;
                        }
                    }
                }
                if(edit.Kind == EditKind::STATES)
                {
                    for(SceneEdit& existing : top.Edits)
                    {
                        if(existing.Kind == EditKind::STATES)
                        {
                            same = &existing;
                        }
                    }
                }
                if(same != nullptr && edit.Kind == EditKind::EDITOR_DATA)
                {
                    same->EditorAfter = std::move(edit.EditorAfter);
                    same->IndexAfter = edit.IndexAfter;
                }
                else if(same != nullptr && edit.Kind == EditKind::STATES)
                {
                    same->StatesAfter = std::move(edit.StatesAfter);
                    same->AffectsStartState = same->AffectsStartState || edit.AffectsStartState;
                }
                else if(same != nullptr)
                {
                    same->After = std::move(edit.After);
                }
                else
                {
                    top.Edits.push_back(std::move(edit));
                }
            }
            top.Bytes = 0;
            for(const SceneEdit& edit : top.Edits)
            {
                top.Bytes += estimateEditBytes(edit);
            }
            //the merged record leads to a state that did not exist before
            top.Serial = mNextSerial++;
            top.ChangesDocument = changesDocument(top);
            top.ChangesModel = changesModel(top);
            mBytes += top.Bytes;
        }
        else
        {
            record.Serial = mNextSerial++;
            record.ChangesDocument = changesDocument(record);
            record.ChangesModel = changesModel(record);
            record.Bytes = 0;
            for(const SceneEdit& edit : record.Edits)
            {
                record.Bytes += estimateEditBytes(edit);
            }
            mBytes += record.Bytes;
            mRecords.push_back(std::move(record));
            mPosition++;
        }
        Trim();
    }

    void UndoStack::Trim()
    {
        while(mRecords.size() > 1 && (mRecords.size() > mMaxRecords || mBytes > mMaxBytes) && mPosition > 0)
        {
            mBaseSerial = mRecords.front().Serial;
            if(mRecords.front().ChangesDocument)
            {
                mBaseDocumentSerial = mRecords.front().Serial;
            }
            if(mRecords.front().ChangesModel)
            {
                mBaseModelSerial = mRecords.front().Serial;
            }
            mBytes -= mRecords.front().Bytes;
            mRecords.pop_front();
            mPosition--;
        }
    }

    const UndoRecord* UndoStack::PeekUndo() const
    {
        return mPosition > 0 ? &mRecords[mPosition - 1] : nullptr;
    }

    const UndoRecord* UndoStack::PeekRedo() const
    {
        return mPosition < mRecords.size() ? &mRecords[mPosition] : nullptr;
    }

    void UndoStack::MoveBack()
    {
        if(mPosition > 0)
        {
            mPosition--;
        }
    }

    void UndoStack::MoveForward()
    {
        if(mPosition < mRecords.size())
        {
            mPosition++;
        }
    }

    void UndoStack::Clear()
    {
        mRecords.clear();
        mPosition = 0;
        mBytes = 0;
        //a cleared history belongs to a new document state
        mBaseSerial = mNextSerial++;
        mBaseDocumentSerial = mBaseSerial;
        mBaseModelSerial = mBaseSerial;
    }

    uint32_t UndoStack::GetUndoCount() const
    {
        return mPosition;
    }

    uint32_t UndoStack::GetRedoCount() const
    {
        return static_cast<uint32_t>(mRecords.size()) - mPosition;
    }

    uint64_t UndoStack::GetBytes() const
    {
        return mBytes;
    }

    std::vector<std::string> UndoStack::GetUndoNames() const
    {
        std::vector<std::string> names;
        for(uint32_t i = mPosition; i > 0; --i)
        {
            names.push_back(mRecords[i - 1].Command);
        }
        return names;
    }

    std::vector<std::string> UndoStack::GetRedoNames() const
    {
        std::vector<std::string> names;
        for(uint32_t i = mPosition; i < mRecords.size(); ++i)
        {
            names.push_back(mRecords[i].Command);
        }
        return names;
    }

    uint64_t UndoStack::GetStateSerial() const
    {
        return mPosition > 0 ? mRecords[mPosition - 1].Serial : mBaseSerial;
    }

    uint64_t UndoStack::GetModelSerial() const
    {
        for(uint32_t i = mPosition; i > 0; --i)
        {
            if(mRecords[i - 1].ChangesModel)
            {
                return mRecords[i - 1].Serial;
            }
        }
        return mBaseModelSerial;
    }

    uint64_t UndoStack::GetDocumentSerial() const
    {
        //the newest applied step that changed more than the selection
        for(uint32_t i = mPosition; i > 0; --i)
        {
            if(mRecords[i - 1].ChangesDocument)
            {
                return mRecords[i - 1].Serial;
            }
        }
        return mBaseDocumentSerial;
    }
}
